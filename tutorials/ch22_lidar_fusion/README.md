# 22장. LiDAR와 센서 융합

| 파일 | 내용 |
|---|---|
| `src/lidar_fusion/lidar_fusion/scan_math.py` | LaserScan 구간 최소 거리, 구역 판정·히스테리시스(ROS 의존 없음, 단위 테스트 10개) |
| `src/lidar_fusion/lidar_fusion/obstacle_distance.py` | `/scan` → `obstacle/distance`(Float32), `obstacle/zone`(String, CLEAR·WARN·STOP) |
| `src/lidar_fusion/config/ekf.yaml` | robot_localization EKF: 바퀴 오도메트리(vx, vy) + IMU(yaw 각속도) |
| `src/lidar_fusion/config/bridge_no_tf.yaml` | TurtleBot3 브리지 설정에서 `/tf`만 뺀 것(EKF가 odom → base_footprint 발행) |
| `src/lidar_fusion/launch/tb3_fusion.launch.py` | TurtleBot3 Headless Gazebo + EKF (`ekf_tf`, `ekf`, `world_file` 인자) |
| `src/lidar_fusion/worlds/box_world.sdf` | x = 2.0 m에 상자 하나가 있는 월드 |
| `obstacle_check.py`, `run_obstacle_check.sh` | 상자 쪽으로 주행하며 노드의 거리를 참값 계산과 비교, STOP에서 정지 |
| `run_fusion.sh` | EKF를 붙인 채 주행 패턴을 돌며 `/odom`·`/odometry/filtered`를 참값과 비교(21장 odom_lab 필요) |

```bash
source /opt/ros/jazzy/setup.bash
(cd ../ch21_odometry && colcon build)          # run_fusion.sh가 odom_lab을 쓴다
colcon build && colcon test && colcon test-result
./run_obstacle_check.sh
./run_fusion.sh square 3 true                  # EKF가 TF 발행
./run_fusion.sh square 3 false                 # Gazebo 플러그인이 TF 발행, EKF는 토픽만
```

알아 둘 점

- TurtleBot3 Gazebo IMU의 `frame_id`는 `waffle_pi/imu_link/tb3_imu`로 TF 트리에 없습니다. launch에서 `imu_link`에 정적 변환으로 잇습니다.
- `odom → base_footprint`를 Gazebo 플러그인과 EKF가 함께 발행하면 안 됩니다. `ekf_tf:=true`일 때는 브리지에서 `/tf`를 뺍니다.
- 실행 중 `ros_gz_sim create`로 넣은 정적 상자는 GPU LiDAR에 보이지 않았습니다. 그래서 상자를 월드 파일에 넣었습니다.
- `obstacle_check.py`는 STOP을 받으면 멈추고, STOP이 오지 않으면 `LIMIT_X`(x = 1.62 m)에서 강제로 멈춘 뒤 실패로 끝납니다(`stopped_by`: `STOP` / `limit`). 처음 값 1.5 m는 기대 거리가 0.314 m라 STOP 경계 0.3 m보다 먼저 측정을 끝내, 노드가 STOP을 내는데도 결과에 남지 않는 실행이 많았습니다(기록 1/12 → 고친 뒤 12/12).
- `release_margin`(기본 0.05 m): 구역을 빠져나올 때 더 멀어져야 하는 거리. 경계 앞 4곳에 60초씩 세웠을 때 STOP이 풀린 횟수가 164회 → 0회.
- `zone_beams`(기본 1): 경계 안에 있어야 하는 빔 수. 3으로 올리면 튀는 빔 1~2개는 거르지만(오정지 60/60 → 0/60), 지름 10 mm 기둥의 STOP이 0.30 m → 0.20 m로 늦어집니다. 못 보고 지나가는 쪽이 위험해 기본값은 1이며, 빔 하나만 튀어도 STOP이 되는 성질은 남아 있습니다.
- `hold_stop_blind`(기본 true): STOP에서 유효한 거리가 모두 사라지면 STOP을 유지합니다. 차체 위로 지나가는 물체 밑으로 들어가면 0.12 m 안쪽에서 `-inf`, 약 0.06 m에서 `+inf`가 나와, 처음 노드는 STOP이 CLEAR로 풀렸습니다(3/3 → 0/3). 대신 앞이 완전히 빈 곳에서는 STOP이 저절로 풀리지 않으므로, 확인한 뒤 false로 바꿔 풉니다(22-4).
