// 차동 구동 로봇을 단순화한 유니사이클 모델의 위치 적분 — ROS 2와 무관한 순수 함수
#pragma once

namespace hello_cpp
{

struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double theta{0.0};
};

// 선속도 v [m/s], 각속도 w [rad/s]로 dt [s] 동안 움직인 뒤의 자세를 돌려준다.
Pose2D integrate(const Pose2D & pose, double v, double w, double dt);

}  // namespace hello_cpp
