---
name: ros2-simulation-testing
description: Gazebo Harmonic(gz sim) + ROS 2 Jazzy를 화면 없이(Headless) 실행하고, 시뮬레이션으로 노드를 자동 검증·종료하는 방법. 서버에서 시뮬레이션을 띄우거나, launch 파일을 만들거나, 실행 결과를 측정·테스트할 때 사용한다.
---

# Headless 시뮬레이션 실행과 자동 검증

## 1. Gazebo를 화면 없이 띄우기

```python
IncludeLaunchDescription(PythonLaunchDescriptionSource(
    os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
    launch_arguments={'gz_args': f'-r -s --headless-rendering -v 2 {world}',
                      'on_exit_shutdown': 'true'}.items())
```

- `-s` 서버만, `-r` 바로 시작, `--headless-rendering` 카메라·GPU LiDAR를 화면 없이 렌더링(없으면 센서가 안 나온다)
- **공식 예제 launch가 GUI를 강제하는 경우가 많다.** 화면 없는 서버에서는 그대로 쓰지 말고 구성 요소를 직접 부른다
  - `turtlebot3_gazebo/turtlebot3_world.launch.py`: gz GUI(`-g`)를 항상 함께 띄우고 on_exit_shutdown이라 GUI 실패 시 전체 종료
    → `gz_sim.launch.py`(서버만) + `robot_state_publisher.launch.py` + `spawn_turtlebot3.launch.py`를 직접 include
  - `turtlebot3_navigation2/navigation2.launch.py`: RViz를 항상 띄우고 `use_sim_time` 기본값 false
  - `ur_simulation_gz/ur_sim_moveit.launch.py`: RViz 강제
- 모델 경로: `AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', <pkg>/models)`
- 환경 변수가 필요한 launch(예: `TURTLEBOT3_MODEL`)는 include **앞에** `SetEnvironmentVariable`을 둔다

## 2. 시뮬레이션 시간

- 시뮬레이션과 함께 도는 **모든 노드**에 `use_sim_time: True`를 준다. 하나라도 빠지면 TF·타임아웃이 어긋난다
- `/clock`이 브리지되는지 확인(`ros_gz_bridge`의 `/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock`)
- 이전 실행의 Gazebo가 남아 있으면 `/clock`이 섞여 "jump back in time"이 난다 → 실행 전 `pgrep -af "gz sim"`
- use_sim_time 노드에서 `rclpy.spin_once(node, timeout_sec=1.0)`은 `/clock`(1 kHz) 때문에 거의 즉시 돌아온다.
  "spin_once 한 번 = 약 1초"를 가정한 루프는 수 ms마다 돈다 → 경과 시간은 `time.monotonic()`으로 직접 잰다

## 3. QoS

- LiDAR·카메라·IMU는 보통 `BEST_EFFORT`로 발행된다 → 구독은 `qos_profile_sensor_data`. 기본(RELIABLE) 구독은 아무것도 못 받는다
- 늦게 붙는 구독자가 받아야 하는 상태 토픽은 `TRANSIENT_LOCAL` + `RELIABLE`로 발행
- 구독이 안 되면 `ros2 topic info -v <topic>`으로 양쪽 QoS를 비교

## 4. 실행·종료를 스크립트로

```bash
setsid ros2 launch <pkg> <file>.launch.py > run.log 2>&1 &
PG=$!                                   # setsid로 띄우면 PID = 프로세스 그룹 ID
# ... 측정 ...
for sig in INT TERM KILL; do kill -"$sig" -- -"$PG" 2>/dev/null; sleep 3; done
pgrep -a -g "$PG" || echo "모두 종료"
```

- Ctrl+C는 프로세스 그룹 전체에 SIGINT를 보낸다. 스크립트에서도 그룹 단위로 보낸다
- `pkill -f <패턴>`은 자기 셸까지 죽일 수 있다. `pgrep -af "[g]z sim"`처럼 첫 글자를 대괄호로 감싸 자기 자신을 제외한다
- 반복 실험은 실행마다 로그 파일을 따로 남긴다(간헐 실패 원인 추적용). 무작위 요소는 시드를 기록한다

## 5. 측정 요령

- 주기: 시뮬레이션 시간 기준으로 일정 구간 메시지 수를 센다
- 위치: 로봇 최종 위치는 TF(`map`→`base_footprint`)로 읽는다. `amcl_pose`는 일정 거리를 움직여야 갱신되어 늦을 수 있다
- 결과는 JSON으로 출력해 사람과 도구가 모두 읽게 한다
- 실행 확인은 "프로세스가 떴다"가 아니라 계약(토픽·상태·위치)을 직접 관찰해서 판정한다
