#include <gtest/gtest.h>

#include <cmath>

#include "hello_cpp/unicycle.hpp"

using hello_cpp::Pose2D;
using hello_cpp::integrate;

TEST(Unicycle, StraightLine)
{
  Pose2D p;
  for (int i = 0; i < 30; ++i) {
    p = integrate(p, 0.2, 0.0, 0.1);   // 0.2 m/s로 3초
  }
  EXPECT_NEAR(p.x, 0.6, 1e-9);
  EXPECT_NEAR(p.y, 0.0, 1e-9);
}

TEST(Unicycle, RotateInPlace)
{
  Pose2D p = integrate(Pose2D{}, 0.0, M_PI / 2.0, 1.0);
  EXPECT_NEAR(p.x, 0.0, 1e-9);
  EXPECT_NEAR(p.theta, M_PI / 2.0, 1e-9);
}

TEST(Unicycle, FullCircleReturnsToStart)
{
  Pose2D p;
  const int steps = 1000;
  const double dt = 2.0 * M_PI / steps;   // w = 1 rad/s로 한 바퀴
  for (int i = 0; i < steps; ++i) {
    p = integrate(p, 0.5, 1.0, dt);
  }
  EXPECT_NEAR(p.x, 0.0, 1e-6);
  EXPECT_NEAR(p.y, 0.0, 1e-6);
}

TEST(Unicycle, ThetaIsWrapped)
{
  Pose2D p = integrate(Pose2D{0.0, 0.0, 3.0}, 0.0, 1.0, 1.0);
  EXPECT_LE(p.theta, M_PI);
  EXPECT_NEAR(p.theta, 4.0 - 2.0 * M_PI, 1e-9);
}
