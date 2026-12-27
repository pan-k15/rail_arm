#include "robot_arm_hardware/arm_model.hpp"

#include <limits>
#include <stdexcept>

#include <kdl_parser/kdl_parser.hpp>

namespace robot_arm_hardware
{
ArmModel::ArmModel(const std::string & urdf, const std::vector<std::string> & axes)
{
  if (!kdl_parser::treeFromString(urdf, tree_)) {
    throw std::runtime_error("cannot build a KDL tree from the URDF");
  }
  for (const auto & name : axes) {
    bool found = false;
    for (const auto & [link, element] : tree_.getSegments()) {
      const auto & joint = element.segment.getJoint();
      if (joint.getName() == name && joint.getType() != KDL::Joint::Fixed) {
        index_.push_back(element.q_nr);
        found = true;
      }
    }
    if (!found) {
      throw std::runtime_error("joint " + name + " is not a moving joint of the URDF");
    }
  }
  const unsigned int n = tree_.getNrOfJoints();
  q_ = KDL::JntArray(n);
  zero_ = KDL::JntArray(n);
  effort_ = KDL::JntArray(n);
  dynamics_ = std::make_unique<KDL::TreeIdSolver_RNE>(tree_, KDL::Vector(0.0, 0.0, -9.81));
  kinematics_ = std::make_unique<KDL::TreeFkSolverPos_recursive>(tree_);
}

void ArmModel::fill(const std::vector<double> & q)
{
  for (std::size_t i = 0; i < index_.size(); ++i) {
    q_(index_[i]) = q[i];
  }
}

void ArmModel::gravity(const std::vector<double> & q, std::vector<double> & effort)
{
  fill(q);
  dynamics_->CartToJnt(q_, zero_, zero_, no_wrench_, effort_);
  for (std::size_t i = 0; i < index_.size(); ++i) {
    effort[i] = effort_(index_[i]);
  }
}

double ArmModel::height(const std::string & link, const std::vector<double> & q)
{
  fill(q);
  KDL::Frame frame;
  if (kinematics_->JntToCart(q_, frame, link) < 0) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  return frame.p.z();
}
}  // namespace robot_arm_hardware
