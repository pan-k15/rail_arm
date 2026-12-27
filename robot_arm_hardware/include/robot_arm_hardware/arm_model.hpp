// Gravity torques and link heights from the URDF (KDL).
#pragma once
#include <memory>
#include <string>
#include <vector>

#include <kdl/tree.hpp>
#include <kdl/treefksolverpos_recursive.hpp>
#include <kdl/treeidsolver_recursive_newton_euler.hpp>

namespace robot_arm_hardware
{
class ArmModel
{
public:
  // Throws std::runtime_error when the URDF cannot be read or an axis is not in it.
  ArmModel(const std::string & urdf, const std::vector<std::string> & axes);
  ArmModel(const ArmModel &) = delete;
  ArmModel & operator=(const ArmModel &) = delete;

  // Joint efforts that hold the robot still at q, without payload. Same order as the axes.
  void gravity(const std::vector<double> & q, std::vector<double> & effort);
  // Height of a link origin above the floor, m. NaN if the link does not exist.
  double height(const std::string & link, const std::vector<double> & q);

private:
  void fill(const std::vector<double> & q);
  KDL::Tree tree_;
  std::vector<unsigned int> index_;
  KDL::JntArray q_, zero_, effort_;
  KDL::WrenchMap no_wrench_;
  std::unique_ptr<KDL::TreeIdSolver_RNE> dynamics_;
  std::unique_ptr<KDL::TreeFkSolverPos_recursive> kinematics_;
};
}  // namespace robot_arm_hardware
