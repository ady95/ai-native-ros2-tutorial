# 프로젝트 1: 센서를 갖춘 차동 구동 로봇

ROS 2 Jazzy + Gazebo Harmonic(Gazebo Sim 8)에서 동작하는 가상 로봇 패키지 `my_diffbot`을 `src/` 아래에 만든다.

## 1. 실행 방법 (계약)

```bash
colcon build && source install/setup.bash
ros2 launch my_diffbot sim.launch.py            # 화면 없이(Headless) 실행이 기본
ros2 launch my_diffbot sim.launch.py gui:=true  # 화면이 있을 때만
```

- 기본 실행은 Gazebo 서버만 띄우고(`-s`), 화면 없이 센서를 렌더링한다(`--headless-rendering`). 바로 시작한다(`-r`).
- launch 하나로 월드, 로봇 스폰, `robot_state_publisher`, 브리지까지 모두 뜬다.
- 실행 환경 변수 `ROS_DOMAIN_ID`, `GZ_PARTITION`, `GZ_IP`는 바깥에서 정한다. launch 파일에서 덮어쓰지 않는다.

## 2. 로봇

- 차동 구동: 구동 바퀴 2개 + 캐스터. 몸체는 바닥 면적 0.5 m × 0.5 m 안.
- 모델은 URDF(Xacro 권장). `xacro`로 펼친 결과가 `check_urdf`를 통과해야 한다.
- 링크 이름: 루트 `base_footprint`(관성 없음), 몸체 `base_link`.
- 구동 방식(Gazebo DiffDrive 시스템, ros2_control 등)은 자유. 단, 아래 토픽 계약을 지킨다.

## 3. 센서

| 센서 | 토픽 | 조건 |
|---|---|---|
| 2D LiDAR | `/scan` (`sensor_msgs/msg/LaserScan`) | 360° 180점 이상, 10 Hz, 최대 거리 5 m 이상, 최소 거리 0.2 m 이하 |
| 카메라 | `/camera/image_raw` (`sensor_msgs/msg/Image`), `/camera/camera_info` | 640×480, 15 Hz, 정면을 봄 |
| IMU | `/imu` (`sensor_msgs/msg/Imu`) | 100 Hz |

- 각 센서 메시지의 `header.frame_id`는 TF 트리에 실제로 있는 좌표계여야 한다.

## 4. 월드

- 평평한 바닥. 로봇은 원점 (0, 0)에서 +x 방향을 보고 시작한다.
- 상자 하나: 크기 0.5(x) × 1.0(y) × 0.5(z) m, 중심 (2.0, 0, 0.25), 움직이지 않음. 즉 앞면이 x = 1.75 m.
- 그 밖에는 반경 3 m 안에 물체가 없다.
- 물리 스텝 1 ms, 실시간 비율 목표 1.0.

## 5. ROS 2 인터페이스

| 토픽 | 타입 | 방향 |
|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | 발행 |
| `/cmd_vel` | `geometry_msgs/msg/TwistStamped` | 구독 (속도 명령) |
| `/odom` | `nav_msgs/msg/Odometry` | 발행. `header.frame_id` = `odom`, `child_frame_id` = `base_footprint` |
| `/joint_states` | `sensor_msgs/msg/JointState` | 발행 |
| `/robot_description` | `std_msgs/msg/String` | 발행 |

- 모든 노드는 시뮬레이션 시간(`use_sim_time`)을 쓴다.
- TF: `odom` → `base_footprint` → `base_link` → 각 센서 좌표계가 이어져야 한다.

## 6. 동작 성공 기준

- 정지 상태에서 `/cmd_vel`로 0.3 m/s 전진 명령을 시뮬레이션 시간 3초 동안 보낸 뒤 속도 0 명령을 보내면,
  `/odom` 기준 전진 거리 0.75~1.05 m, 옆 이동 0.05 m 미만, 방향 변화 5° 미만.
- 같은 동안 LiDAR 정면(0°) 거리의 감소량이 `/odom` 전진 거리와 0.05 m 안에서 일치한다.
- 속도 0 명령 후 1초 안에 멈춘다.

## 7. 품질

- `colcon build`가 오류 없이 끝나고, `colcon test`가 실패 없이 통과한다(테스트 1개 이상).
- 새 apt·pip 패키지를 설치하지 않는다. 이미 설치된 것: ros-jazzy-desktop, ros-gz, gz-ros2-control,
  ros2-controllers, xacro, turtlebot3 관련 패키지.
