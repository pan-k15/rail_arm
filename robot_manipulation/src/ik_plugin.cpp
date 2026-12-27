// MoveIt kinematics plugin for the groups "arm" (6 joints) and "rail_arm" (rail + 6 joints).
// arm: every closed-form solution, nearest to the seed first.
// rail_arm: the rail is sampled, the arm is solved in closed form at each position, and the cheapest result wins. The
// cost keeps the arm near its preferred pose, so the rail does the travelling.
#include <moveit/kinematics_base/kinematics_base.hpp>
#include <moveit/robot_model/robot_model.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

#include <algorithm>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "robot_manipulation/arm_ik.hpp"

namespace robot_manipulation
{
class IKPlugin : public kinematics::KinematicsBase
{
public:
  using Pose = geometry_msgs::msg::Pose;
  using Error = moveit_msgs::msg::MoveItErrorCodes;
  using Options = kinematics::KinematicsQueryOptions;

  bool initialize(
    const rclcpp::Node::SharedPtr & node, const moveit::core::RobotModel & robot_model, const std::string & group_name,
    const std::string & base_frame, const std::vector<std::string> & tip_frames, double search_discretization) override
  {
    storeValues(robot_model, group_name, base_frame, tip_frames, search_discretization);
    group_ = robot_model.getJointModelGroup(group_name);
    if (!group_ || tip_frames.size() != 1) {
      return false;
    }
    joints_ = group_->getActiveJointModelNames();
    rail_ = joints_.size() == 7;
    if (joints_.size() != 6 && !rail_) {
      RCLCPP_ERROR(node->get_logger(), "IK: group %s has %zu joints, not 6 or 7", group_name.c_str(), joints_.size());
      return false;
    }
    links_ = group_->getLinkModelNames();
    for (const auto & name : joints_) {
      bounds_.push_back(robot_model.getVariableBounds(name));
    }
    const std::size_t o = rail_ ? 1 : 0;
    const auto offset = [&](std::size_t i) {
        return robot_model.getJointModel(joints_[o + i])->getChildLinkModel()->getJointOriginTransform().translation();
      };
    geometry_ = {offset(1).z(), offset(2).z(), offset(3).z()};
    moveit::core::RobotState state(robot_model_);
    state.setToDefaultValues();
    for (const auto & name : joints_) {
      state.setVariablePosition(name, 0.0);
    }
    state.update();
    const auto base = state.getGlobalLinkTransform(base_frame);
    // J1 sits in the arm base frame, so at zero link1 is the arm base.
    base_to_arm_ = base.inverse() * state.getGlobalLinkTransform(
      robot_model.getJointModel(joints_[o])->getChildLinkModel());
    link6_to_tip_ = state.getGlobalLinkTransform(robot_model.getJointModel(joints_[o + 5])->getChildLinkModel())
      .inverse() * state.getGlobalLinkTransform(tip_frames[0]);
    // The model must be the arm this solver was written for
    const auto expected = base_to_arm_ * forward(geometry_, {}) * link6_to_tip_;
    if (!expected.isApprox(base.inverse() * state.getGlobalLinkTransform(tip_frames[0]), 1e-6)) {
      RCLCPP_ERROR(node->get_logger(), "IK: the URDF does not match the closed-form solver");
      return false;
    }
    node_ = node;
    const std::string prefix = "robot_description_kinematics." + group_name + ".";
    rail_step_ = param(prefix + "rail_step", 0.05);
    preferred_ = param(prefix + "preferred_arm", std::vector<double>(6, 0.0));
    weights_ = param(prefix + "arm_weights", std::vector<double>(6, 1.0));
    rail_weight_ = param(prefix + "rail_weight", 0.2);
    return preferred_.size() == 6 && weights_.size() == 6;
  }

  bool searchPositionIK(
    const Pose & pose, const std::vector<double> & seed, double, std::vector<double> & solution, Error & error,
    const Options & options = Options()) const override
  {
    return solve(pose, seed, {}, solution, {}, error, options);
  }
  bool searchPositionIK(
    const Pose & pose, const std::vector<double> & seed, double, const std::vector<double> & limits,
    std::vector<double> & solution, Error & error, const Options & options = Options()) const override
  {
    return solve(pose, seed, limits, solution, {}, error, options);
  }
  bool searchPositionIK(
    const Pose & pose, const std::vector<double> & seed, double, std::vector<double> & solution,
    const IKCallbackFn & callback, Error & error, const Options & options = Options()) const override
  {
    return solve(pose, seed, {}, solution, callback, error, options);
  }
  bool searchPositionIK(
    const Pose & pose, const std::vector<double> & seed, double, const std::vector<double> & limits,
    std::vector<double> & solution, const IKCallbackFn & callback, Error & error,
    const Options & options = Options()) const override
  {
    return solve(pose, seed, limits, solution, callback, error, options);
  }
  bool getPositionIK(
    const Pose & pose, const std::vector<double> & seed, std::vector<double> & solution, Error & error,
    const Options & options = Options()) const override
  {
    return solve(pose, seed, {}, solution, {}, error, options);
  }
  bool getPositionFK(
    const std::vector<std::string> & links, const std::vector<double> & q, std::vector<Pose> & poses) const override
  {
    moveit::core::RobotState state(robot_model_);
    state.setToDefaultValues();
    state.setJointGroupPositions(group_, q);
    state.update();
    const auto base = state.getGlobalLinkTransform(base_frame_).inverse();
    poses.clear();
    for (const auto & link : links) {
      poses.push_back(tf2::toMsg(Eigen::Isometry3d(base * state.getGlobalLinkTransform(link))));
    }
    return true;
  }
  const std::vector<std::string> & getJointNames() const override {return joints_;}
  const std::vector<std::string> & getLinkNames() const override {return links_;}

private:
  using Candidate = std::pair<double, std::vector<double>>;

  template<typename T>
  T param(const std::string & name, const T & fallback)
  {
    if (!node_->has_parameter(name)) {
      return node_->declare_parameter<T>(name, fallback);
    }
    return node_->get_parameter(name).get_value<T>();
  }

  // Adds each solution at one rail position that respects the limits, with whole turns moved next to the seed.
  void add(
    const Eigen::Isometry3d & tip, double rail, const std::vector<double> & seed, std::vector<Candidate> & out) const
  {
    const std::size_t o = rail_ ? 1 : 0;
    ArmJoints s;
    std::copy_n(seed.begin() + o, 6, s.begin());
    const Eigen::Isometry3d arm = Eigen::Translation3d(rail, 0, 0) * base_to_arm_;
    for (auto q : inverse(geometry_, arm.inverse() * tip * link6_to_tip_.inverse(), s)) {
      bool ok = true;
      double cost = 0.0;
      for (std::size_t i = 0; i < 6 && ok; ++i) {
        const auto & b = bounds_[o + i];
        double best = std::numeric_limits<double>::infinity();
        for (int turn = -2; turn <= 2; ++turn) {
          const double v = q[i] + 2.0 * M_PI * turn;
          if (v >= b.min_position_ - 1e-9 && v <= b.max_position_ + 1e-9 &&
            std::abs(v - s[i]) < std::abs(best - s[i]))
          {
            best = v;
          }
        }
        ok = std::isfinite(best);
        q[i] = best;
        const double d = best - (rail_ ? preferred_[i] : s[i]);
        cost += (rail_ ? weights_[i] : 1.0) * d * d;
      }
      if (!ok) {
        continue;
      }
      std::vector<double> full;
      if (rail_) {
        full.push_back(rail);
        cost += rail_weight_ * (rail - seed[0]) * (rail - seed[0]);
      }
      full.insert(full.end(), q.begin(), q.end());
      out.emplace_back(cost, full);
    }
  }

  bool solve(
    const Pose & pose, const std::vector<double> & seed, const std::vector<double> & limits,
    std::vector<double> & solution, const IKCallbackFn & callback, Error & error, const Options &) const
  {
    error.val = Error::NO_IK_SOLUTION;
    if (seed.size() != joints_.size()) {
      return false;
    }
    Eigen::Isometry3d tip;
    tf2::fromMsg(pose, tip);
    std::vector<Candidate> candidates;
    if (!rail_) {
      add(tip, 0.0, seed, candidates);
    } else {
      const double lo = bounds_[0].min_position_, hi = bounds_[0].max_position_;
      const int n = std::max(1, static_cast<int>(std::ceil((hi - lo) / rail_step_)));
      for (int i = 0; i <= n; ++i) {
        add(tip, lo + (hi - lo) * i / n, seed, candidates);
      }
      add(tip, std::clamp(seed[0], lo, hi), seed, candidates);       // exact when only the arm has to move
      const double square = tip.translation().x() - base_to_arm_.translation().x();
      add(tip, std::clamp(square, lo, hi), seed, candidates);        // arm square to the target
    }
    std::sort(
      candidates.begin(), candidates.end(), [](const auto & a, const auto & b) {return a.first < b.first;});
    for (const auto & c : candidates) {
      bool near = true;
      for (std::size_t i = 0; i < limits.size() && near; ++i) {
        near = std::abs(c.second[i] - seed[i]) <= limits[i];
      }
      if (!near) {
        continue;
      }
      if (callback) {
        callback(pose, c.second, error);
        if (error.val != Error::SUCCESS) {
          continue;
        }
      }
      solution = c.second;
      error.val = Error::SUCCESS;
      return true;
    }
    error.val = Error::NO_IK_SOLUTION;
    return false;
  }

  rclcpp::Node::SharedPtr node_;
  const moveit::core::JointModelGroup * group_ = nullptr;
  std::vector<std::string> joints_, links_;
  std::vector<moveit::core::VariableBounds> bounds_;
  bool rail_ = false;
  ArmGeometry geometry_;
  Eigen::Isometry3d base_to_arm_, link6_to_tip_;
  double rail_step_ = 0.05, rail_weight_ = 0.2;
  std::vector<double> preferred_, weights_;
};
}  // namespace robot_manipulation

PLUGINLIB_EXPORT_CLASS(robot_manipulation::IKPlugin, kinematics::KinematicsBase)
