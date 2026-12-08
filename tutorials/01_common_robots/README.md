# 01. 책 공통 로봇: TurtleBot3 + UR

이 책의 실습은 두 로봇을 씁니다. 둘 다 공식 apt 패키지로 설치하고, 화면 없는(Headless) 서버에서도 돌아갑니다.

| 로봇 | 쓰는 장 | 패키지 |
|---|---|---|
| TurtleBot3 (waffle_pi) | Nav2·SLAM·센서·AI 인식 | turtlebot3, turtlebot3_simulations |
| UR (ur5e) | MoveIt 2·Pick-and-Place | ur, ur_simulation_gz, ur_moveit_config |

```bash
sudo apt install -y ros-jazzy-turtlebot3 ros-jazzy-turtlebot3-simulations \
  ros-jazzy-ur ros-jazzy-ur-simulation-gz ros-jazzy-ur-moveit-config
```

## TurtleBot3

```bash
cd turtlebot3
./run_tb3_check.sh 3        # Gazebo 점검 3회 → results/tb3_<i>.json
./run_tb3_nav2.sh amcl      # 기존 지도 + AMCL로 목표 4곳 주행
./run_tb3_nav2.sh slam      # SLAM으로 지도를 만들며 주행, results/tb3_slam_map.* 저장
```

정상 결과

| 항목 | 기준 |
|---|---|
| `rtf` | 약 1.0 |
| `/scan`, `/imu`, `/camera/image_raw`, `/odom` | 10 / 200 / 30 / 50 Hz |
| `drive.odom_dist_m` | 약 0.58 (0.2 m/s × 3 s) |
| Nav2 | `"success": 4, "total": 4` |

알아 둘 점

- 공식 `turtlebot3_world.launch.py`는 GUI를 항상 함께 띄워, 화면 없는 서버에서는 전체가 종료됩니다. 그래서 `tb3_headless.launch.py`를 씁니다. 화면이 있으면 `gui:=true`.
- 공식 `turtlebot3_navigation2/navigation2.launch.py`는 RViz를 항상 띄우고 `use_sim_time` 기본값이 `false`입니다. 시뮬레이션에서는 `nav2_bringup/bringup_launch.py`에 `use_sim_time:=True`를 주어 부릅니다.
- SLAM 초기에는 지도가 LiDAR(3.5 m)가 본 범위뿐이라, 그 밖의 목표는 즉시 거부됩니다(`Goal Coordinates ... was outside bounds`). 점검 스크립트는 지도 경계까지 먼저 갔다가 목표로 갑니다.
- IMU 메시지의 `frame_id`가 TF에 없는 이름(`waffle_pi/imu_link/tb3_imu`)입니다. IMU를 융합할 때는 `imu_link`로 바꿔야 합니다.

## UR

```bash
cd ur
./run_ur_check.sh 5         # UR Gazebo + MoveIt 2 시나리오 5회 → results/ur_<i>.json
```

관절 목표 3개, 자세 목표 3개, 벽을 세운 뒤 우회하는 자세 목표 1개를 계획하고 Gazebo에서 실행합니다.
정상이라면 `"success": 7, "total": 7`이고, 벽이 있을 때 궤적 시간이 더 깁니다(약 1.3 s → 3 s).

알아 둘 점

- 공식 `ur_sim_moveit.launch.py`는 RViz와 Gazebo GUI를 항상 켭니다. `ur_headless.launch.py`는 같은 launch 파일을 GUI 없이 부릅니다.
- `Semantic description is not specified for the same robot as the URDF` 오류 문구가 나오지만 계획·실행에는 영향이 없습니다.
- UR은 손목이 옆으로 튀어나와 있어, 목표가 장애물에 너무 가까우면 IK 해에 따라 목표 자세 자체가 충돌합니다. 이때 계획 시간을 늘려도 소용이 없습니다.

### Pick-and-Place

흡착 그리퍼로 상자를 집어 옮기는 예제는 [`ur/pick_place`](ur/pick_place/README.md)에 있습니다.

## 화면으로 보기

서버에 화면이 없으면 `foxglove_bridge`를 함께 띄우고 다른 PC의 Foxglove로 봅니다(`00_env_check/README.md` 참고).

검증 환경: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Sim 8.15.0, turtlebot3_simulations 2.3.7, Nav2 1.3.14, ur_simulation_gz 2.6.0, ur_moveit_config 3.10.0, MoveIt 2.12.4.
