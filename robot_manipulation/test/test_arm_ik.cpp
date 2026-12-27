#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <random>

#include "robot_manipulation/arm_ik.hpp"

using namespace robot_manipulation;  // NOLINT

namespace
{
double error(const Eigen::Isometry3d & a, const Eigen::Isometry3d & b) {return (a.matrix() - b.matrix()).norm();}
double off(double a, double b) {return std::abs(std::remainder(a - b, 2.0 * M_PI));}
}  // namespace

TEST(ArmIK, RandomRoundTrip)
{
  const ArmGeometry g;
  std::mt19937 rng(1);
  std::uniform_real_distribution<double> u(-1.0, 1.0);
  const ArmJoints limit{2.96, 2.09, 2.61, 3.14, 2.09, 3.14};
  for (int n = 0; n < 20000; ++n) {
    ArmJoints q;
    for (int i = 0; i < 6; ++i) {
      q[i] = u(rng) * limit[i];
    }
    const auto target = forward(g, q);
    const auto all = inverse(g, target, {});
    ASSERT_EQ(all.size(), 8u);
    bool found = false;
    for (const auto & s : all) {
      ASSERT_LT(error(forward(g, s), target), 1e-6);
      double worst = 0.0;
      for (int i = 0; i < 6; ++i) {
        worst = std::max(worst, off(s[i], q[i]));
      }
      found = found || worst < 1e-5;
    }
    ASSERT_TRUE(found);
  }
}

TEST(ArmIK, Singular)
{
  const ArmGeometry g;
  for (const ArmJoints & q : {ArmJoints{0, 0, 0, 0, 0, 0}, ArmJoints{0.5, 0.3, 0.8, 0.4, 0, -1.0},
      ArmJoints{0.5, 0.3, 0.0, 0.4, 0.7, 1.0}, ArmJoints{0.2, 0.5, -1.0, 0.3, 0.9, 0.1}})
  {
    const auto target = forward(g, q);
    const auto all = inverse(g, target, q);
    ASSERT_FALSE(all.empty());
    for (const auto & s : all) {
      EXPECT_LT(error(forward(g, s), target), 1e-6);
    }
  }
}

TEST(ArmIK, OutOfReach)
{
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.translation() = Eigen::Vector3d(0.71, 0, 0.16);
  EXPECT_TRUE(inverse(ArmGeometry{}, t, {}).empty());
}
