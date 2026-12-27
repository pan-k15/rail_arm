#include "robot_manipulation/arm_ik.hpp"

#include <algorithm>
#include <cmath>

namespace robot_manipulation
{
namespace
{
using Eigen::AngleAxisd;
using Eigen::Vector3d;
constexpr double kSingular = 1e-7;

double wrap(double a) {return std::remainder(a, 2.0 * M_PI);}
AngleAxisd rz(double a) {return AngleAxisd(a, Vector3d::UnitZ());}
AngleAxisd ry(double a) {return AngleAxisd(a, Vector3d::UnitY());}
}  // namespace

Eigen::Isometry3d forward(const ArmGeometry & g, const ArmJoints & q)
{
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.translate(Vector3d(0, 0, 0));
  t.rotate(rz(q[0]));
  t.translate(Vector3d(0, 0, g.shoulder));
  t.rotate(ry(q[1]));
  t.translate(Vector3d(0, 0, g.upper));
  t.rotate(ry(q[2]));
  t.translate(Vector3d(0, 0, g.fore));
  t.rotate(rz(q[3]) * ry(q[4]) * rz(q[5]));
  return t;
}

std::vector<ArmJoints> inverse(const ArmGeometry & g, const Eigen::Isometry3d & link6, const ArmJoints & seed)
{
  std::vector<ArmJoints> out;
  const Vector3d p = link6.translation();
  const double z = p.z() - g.shoulder;
  const double radius = std::hypot(p.x(), p.y());
  double c3 = (radius * radius + z * z - g.upper * g.upper - g.fore * g.fore) / (2.0 * g.upper * g.fore);
  if (std::abs(c3) > 1.0 + 1e-9) {
    return out;                                        // out of reach
  }
  c3 = std::clamp(c3, -1.0, 1.0);
  const double heading = radius < kSingular ? seed[0] : std::atan2(p.y(), p.x());
  for (const double side : {1.0, -1.0}) {              // facing the point, or reaching over the back
    const double q1 = wrap(side > 0 ? heading : heading + M_PI);
    for (const double elbow : {1.0, -1.0}) {
      const double q3 = elbow * std::acos(c3);
      const double q2 = wrap(
        std::atan2(side * radius, z) - std::atan2(g.fore * std::sin(q3), g.upper + g.fore * std::cos(q3)));
      const Eigen::Matrix3d r = (rz(q1) * ry(q2 + q3)).inverse() * link6.linear();
      const double s5 = std::hypot(r(0, 2), r(1, 2));
      if (s5 < kSingular) {                            // J4 and J6 in line: keep J4 where it is
        const double q4 = seed[3];
        const double turn = std::atan2(r(1, 0), r(1, 1));
        const bool flipped = r(2, 2) < 0.0;
        out.push_back({q1, q2, q3, q4, flipped ? M_PI : 0.0, wrap(flipped ? q4 + turn : turn - q4)});
        continue;
      }
      for (const double flip : {1.0, -1.0}) {
        out.push_back(
          {q1, q2, q3, std::atan2(flip * r(1, 2), flip * r(0, 2)), flip * std::atan2(s5, r(2, 2)),
            std::atan2(flip * r(2, 1), -flip * r(2, 0))});
      }
      if (std::abs(c3) == 1.0) {
        break;                                         // both elbows are the same
      }
    }
    if (radius < kSingular) {
      break;
    }
  }
  return out;
}
}  // namespace robot_manipulation
