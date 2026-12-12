#include "hello_cpp/unicycle.hpp"

#include <cmath>

namespace hello_cpp
{

Pose2D integrate(const Pose2D & pose, double v, double w, double dt)
{
  Pose2D out;
  // 중간 각도를 써서 적분 오차를 줄인다 (2차 룽게-쿠타와 같은 효과)
  const double mid = pose.theta + 0.5 * w * dt;
  out.x = pose.x + v * std::cos(mid) * dt;
  out.y = pose.y + v * std::sin(mid) * dt;
  out.theta = std::atan2(std::sin(pose.theta + w * dt), std::cos(pose.theta + w * dt));
  return out;
}

}  // namespace hello_cpp
