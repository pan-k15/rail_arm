// Gravity model on the real URDF, against torques worked out by hand from its masses.
#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "robot_arm_hardware/arm_model.hpp"

namespace
{
std::string expand()
{
  const std::string cmd = "xacro " + ament_index_cpp::get_package_share_directory("rail_arm_description") +
    "/urdf/rail_arm.urdf.xacro hardware:=mock";
  std::unique_ptr<FILE, int (*)(FILE *)> pipe(popen(cmd.c_str(), "r"), pclose);
  std::string out;
  std::array<char, 4096> buffer;
  while (pipe && fgets(buffer.data(), buffer.size(), pipe.get())) {
    out += buffer.data();
  }
  return out;
}
const std::vector<std::string> kAxes{"rail_joint", "joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
}  // namespace

TEST(ArmModel, GravityAndHeight)
{
  robot_arm_hardware::ArmModel model(expand(), kAxes);
  std::vector<double> e(7);

  model.gravity({0.7, 0, 0, 0, 0, 0, 0}, e);         // straight up: J2 and J3 carry almost nothing
  EXPECT_NEAR(e[0], 0.0, 1e-9);
  EXPECT_LT(std::abs(e[2]), 1.0);

  model.gravity({0, 0, M_PI / 2, 0, 0, 0, 0}, e);    // stretched out level
  // sum of m * g * lever arm from the URDF, without payload: STEP 0 minus 3 kg at the cup
  EXPECT_NEAR(std::abs(e[2]), 64.6 - 3.0 * 9.81 * 0.873, 0.3);
  EXPECT_NEAR(std::abs(e[3]), 28.7 - 3.0 * 9.81 * 0.523, 0.3);
  EXPECT_LT(e[2], 0.0);                              // holds against falling towards +joint2

  EXPECT_NEAR(model.height("suction_tcp", {1.0, 0, 0, 0, 0, 0, 0}), 1.783, 1e-6);
  EXPECT_NEAR(model.height("suction_tcp", {1.0, 0, M_PI / 2, 0, 0, 0, 0}), 0.91, 1e-6);
  EXPECT_TRUE(std::isnan(model.height("no_such_link", std::vector<double>(7, 0.0))));
}

TEST(ArmModel, UnknownJointThrows)
{
  EXPECT_THROW(robot_arm_hardware::ArmModel(expand(), {"joint9"}), std::runtime_error);
}
