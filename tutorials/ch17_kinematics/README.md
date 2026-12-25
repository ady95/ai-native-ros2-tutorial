# 17. 로봇 운동학의 기초

`kinematics_basics` 패키지: 회전 표현, UR5e 정기구학(DH)·수치 역기구학, 차동 구동 오도메트리. numpy만 사용합니다.

| 파일 | 내용 |
|---|---|
| `kinematics_basics/rotations.py` | RPY ↔ 회전 행렬 ↔ 쿼터니언(x, y, z, w), 짐벌 락 처리 |
| `kinematics_basics/ur_kinematics.py` | UR5e DH 정기구학, 수치 야코비안, 감쇠 최소제곱 IK, 조작성 지수 |
| `kinematics_basics/diff_drive.py` | 바퀴 속도 ↔ 로봇 속도, 바퀴 회전각 오도메트리 |
| `rotation_demo`, `ik_demo` | 시뮬레이터 없이 실행하는 데모 |
| `fk_vs_tf` + `launch/ur_model.launch.py` | DH 계산과 robot_state_publisher TF 비교 |
| `odom_check` | 04장 점검용 로봇으로 호 주행, 오도메트리 비교 |

```bash
source /opt/ros/jazzy/setup.bash
cd ~/work/ai-native-ros2-tutorial/tutorials/ch17_kinematics
colcon build --symlink-install && source install/setup.bash
ros2 run kinematics_basics rotation_demo     # 17-1
ros2 run kinematics_basics ik_demo           # 17-2: 해 8개, 손목 특이점
./run_fk_vs_tf.sh                            # 17-2: 최대 차이 1e-10 m 수준
./run_odom_check.sh 0.2 0.4 6.0              # 17-3: Gazebo 필요. results/odom_check.json
colcon test && colcon test-result --verbose  # 18 tests
```

`run_odom_check.sh`는 마지막에 Gazebo가 아는 실제 위치를 출력합니다. 점검용 로봇은 바퀴 축이 `base_footprint`보다 0.1 m 뒤에 있고 실효 바퀴 간격이 약 0.31 m라, 회전이 들어가면 오도메트리와 실제 위치가 달라집니다(17-3 본문).

`run_wheel_width.sh [폭 m] [cylinder|sphere]`는 바퀴 모양만 바꾼 복사본을 제자리에서 돌려 이 원인을 확인합니다. 결과는 `results/width_*/ratio.json`입니다. 폭 0.01 / 0.04 / 0.08 m에서 회전 비율은 1.029 / 1.126 / 1.290, 구형 바퀴에서는 1.000이었습니다.

검증 환경: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Sim 8.15.0, ur_description 3.6.1, diff_drive_controller 4.43.1.
