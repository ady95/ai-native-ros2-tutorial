# 20. 센서와 액추에이터 통합

`sensor_check` 패키지: 노이즈를 넣은 센서 월드와, 명세(YAML) 기반 센서 자동 점검기.

| 파일 | 내용 |
|---|---|
| `worlds/noisy_sensors.sdf` | LiDAR(σ 1 cm), IMU(가속도 σ 0.05, 자이로 z 편향 0.01), 카메라 320×240 15 Hz |
| `config/bridge.yaml` | `/scan`은 `qos_profile: SENSOR_DATA`, 카메라는 `lazy: true` |
| `config/noisy_sensors.yaml` | 보통 명세(통과해야 함) |
| `config/noisy_sensors_strict.yaml` | 엄격한 명세(노이즈·편향 때문에 실패해야 함) |
| `config/env_check_bot.yaml` | 04장 점검용 로봇 명세 |
| `sensor_check/checker.py` | 시뮬레이션 시간 기준 주기·frame_id·값 판정, JSON 출력, 실패 시 종료 코드 1 |

```bash
source /opt/ros/jazzy/setup.bash
cd ~/work/ai-native-ros2-tutorial/tutorials/ch20_sensors
./run_sensor_check.sh        # 결과: results/check_*.json
```

정상 결과: `check_normal` exit=0, `check_strict` exit=1(LiDAR 표준편차·자이로 편향), `check_env_check_bot` exit=0.

다른 로봇에 쓰려면 명세 파일만 새로 쓰고 실행합니다.

```bash
ros2 run sensor_check checker --ros-args -p use_sim_time:=true -p spec:=<명세.yaml>
```

검증 환경: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Sim 8.15.0, ros_gz_bridge 1.0.25.
