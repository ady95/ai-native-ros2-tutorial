# 18. ros2_control과 하드웨어 인터페이스

`control_basics` 패키지: mock 하드웨어 2관절 팔과, 차동 구동 제어기 계단 응답 측정 노드.

| 파일 | 내용 |
|---|---|
| `urdf/mock_arm.urdf.xacro` | `mock_components/GenericSystem`을 쓰는 2관절 팔 |
| `config/mock_arm_controllers.yaml` | joint_state_broadcaster, forward_position_controller, joint_trajectory_controller |
| `launch/mock_arm.launch.py` | robot_state_publisher + ros2_control_node + spawner |
| `control_basics/step_response.py` | 0.3 m/s 계단 명령 → odom 속도 기록 → 지연·상승·정지 시간 |
| `run_mock_arm.sh` | 18-2: ros2 control 명령, 제어기 교체 (시뮬레이터 없음) |
| `run_step_response.sh` | 18-3: 04장 점검용 로봇으로 계단 응답, 제어기 비활성화, Twist 실수 재현 |

```bash
source /opt/ros/jazzy/setup.bash
cd ~/work/ai-native-ros2-tutorial/tutorials/ch18_ros2_control
./run_mock_arm.sh
./run_step_response.sh       # 결과: results/step_active.json, step_inactive.json
```

정상 결과(실측): 지연 약 0.04 s, 90% 도달 약 0.12~0.13 s, 명령을 끊은 뒤 정지까지 약 0.6 s(cmd_vel_timeout 0.5 s). 제어기가 inactive이면 odom이 나오지 않습니다.

검증 환경: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Sim 8.15.0, ros2_control 4.50.0, ros2_controllers 4.43.1, gz_ros2_control 1.2.20.
