// Closed-form inverse kinematics of the arm: J1 about Z, J2 and J3 about Y, spherical wrist Z-Y-Z.
#pragma once
#include <Eigen/Geometry>
#include <array>
#include <vector>

namespace robot_manipulation
{
struct ArmGeometry
{
  double shoulder = 0.16;   // base to J2
  double upper = 0.35;      // J2 to J3
  double fore = 0.35;       // J3 to the wrist centre
};

using ArmJoints = std::array<double, 6>;

// Pose of link6 (origin in the wrist centre) in the arm base frame.
Eigen::Isometry3d forward(const ArmGeometry & g, const ArmJoints & q);

// Every solution (up to 8), angles in -pi..pi, without looking at joint limits. Where the arm is singular,
// the free angle is taken from the seed.
std::vector<ArmJoints> inverse(const ArmGeometry & g, const Eigen::Isometry3d & link6, const ArmJoints & seed);
}  // namespace robot_manipulation
