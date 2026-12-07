# 00. 환경 점검 (Gazebo Harmonic + ros_gz + gz_ros2_control)

설치가 제대로 되었는지 한 번에 확인하는 점검용 로봇입니다.

- 차동 구동 로봇(`diff_drive_controller`) + LiDAR(10 Hz) + 카메라(640×480, 15 Hz) + IMU(100 Hz)
- 로봇 정면 2 m에 박스가 있는 월드
- 점검 스크립트가 `/clock`, 센서 주기, 제어기 반응(0.3 m/s 전진), TF를 측정해 JSON으로 출력

## 필요 패키지

```bash
sudo apt install -y ros-jazzy-ros-gz ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-gz-ros2-control ros-jazzy-xacro
```

## 실행

```bash
cd tutorials/00_env_check
./run_check.sh          # 1회, 결과는 results/stage1_1.json
./run_check.sh 3        # 3회 반복
```

GUI로 보려면(데스크톱 세션):

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install && source install/setup.bash
ros2 launch env_check_bot sim.launch.py headless:=false
```

## 정상 결과 기준

| 항목 | 기준 |
|---|---|
| `measure.rtf` | 약 1.0 |
| `/scan`, `/imu`, `/camera/image_raw` | 10 / 100 / 15 Hz |
| `/joint_states`, `/diff_drive_controller/odom` | 100 / 50 Hz |
| `drive.odom_dx_m` | 약 1.05 (3 s 명령 + 0.5 s 타임아웃) |
| `scan.front_range_m` → `front_range_after_drive_m` | 1.75 → 약 0.70 |
| `tf` | 모두 `true` |

검증 환경: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Sim 8.15.0(Harmonic), ros2_control 4.50.0, gz_ros2_control 1.2.20, NVIDIA GPU.
