# 15. Gazebo와 ROS 2 연동

센서 받침대(LiDAR·IMU)와 상자 하나만 있는 작은 월드로 Gazebo 구조, ros_gz_bridge, `/clock`과 `use_sim_time`을 확인합니다.

| 파일 | 내용 |
|---|---|
| `sensor_world.sdf` | 1 ms 스텝, gpu_lidar(360점 10 Hz), IMU(100 Hz), 정면 2 m 상자(앞면 x = 1.75 m) |
| `bridge.yaml` | `/clock`, `/scan`, `/imu`를 Gazebo → ROS 2로 |
| `sensor_world.launch.py` | Headless Gazebo + 브리지 + 정적 TF. `gui:=true`로 GUI |
| `sensor_check.py` | 토픽 주기, 노드 시계, LiDAR 정면 거리, IMU를 JSON으로. `--wall`이면 `use_sim_time` 끔 |
| `run_sensor_world.sh` | 띄우고 → 두 방식으로 점검 → Gazebo stats의 RTF 출력 → 종료 |

```bash
source /opt/ros/jazzy/setup.bash
cd ~/work/ai-native-ros2-tutorial/tutorials/ch15_gazebo
./run_sensor_world.sh
```

정상 결과: `/clock` 1000 Hz, `/scan` 10 Hz, `/imu` 100 Hz, `front_range_m` 1.75, `acc_z` 9.8, RTF 약 1.0.
`--wall` 결과에서는 노드 시계가 유닉스 시각인데 `/scan`의 stamp는 시뮬레이션 시각이라 서로 맞지 않습니다.

TurtleBot3 센서 점검(15-3)은 `../01_common_robots/turtlebot3/run_tb3_check.sh`를 씁니다.
