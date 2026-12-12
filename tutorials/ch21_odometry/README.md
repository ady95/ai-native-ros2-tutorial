# 21장. 이동형 로봇과 Odometry

TurtleBot3(waffle_pi) Gazebo로 오도메트리를 직접 계산하고, Gazebo 참값과 비교해 오차를 잽니다.

| 파일 | 내용 |
|---|---|
| `src/odom_lab/odom_lab/kinematics.py` | 차동 구동 오도메트리 계산(ROS 의존 없음, 단위 테스트 7개) |
| `src/odom_lab/odom_lab/wheel_odom.py` | `/joint_states` 바퀴 각도 → `/wheel_odom` (`wheel_radius`, `wheel_separation` 파라미터) |
| `src/odom_lab/odom_lab/odom_accuracy.py` | 경로(line·spin·square) 주행 후 `/odom`·`/wheel_odom`·`/odometry/filtered`를 참값과 비교 |
| `run_odom_accuracy.sh` | 시뮬레이션·참값 브리지·wheel_odom·측정을 한 번에 실행하고 정리 |

```bash
source /opt/ros/jazzy/setup.bash
colcon build && colcon test && colcon test-result
./run_odom_accuracy.sh square 3
./run_odom_accuracy.sh line 1 -p wheel_radius:=0.034   # 뒤의 인자는 wheel_odom에 전달
```

결과는 `results/<패턴>_<반복>.json`. 공통 로봇 launch(`../01_common_robots/turtlebot3/tb3_headless.launch.py`)를 씁니다.

알아 둘 점

- 참값은 `/world/default/dynamic_pose/info`(gz `Pose_V`)를 `tf2_msgs/msg/TFMessage`로 브리지해 얻습니다. 이 변환에서 엔티티 이름이 빠지므로 순서(`truth_index`, 기본 0 = 로봇 모델)로 고릅니다.
- TurtleBot3 Gazebo는 `/cmd_vel`이 끊겨도 마지막 속도를 유지합니다. 측정 노드는 끝에 정지 명령을 보냅니다.
- 스크립트는 같은 `ROS_DOMAIN_ID`에 노드가 있으면 시작하지 않고, 끝나거나 중단되면 자기가 띄운 프로세스 그룹을 정리합니다.
