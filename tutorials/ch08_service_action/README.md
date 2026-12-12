# 08. Service와 Action

`service_action_basics` 패키지: 통계 계산 서비스(`stats_server`/`stats_client`), 거리 이동 액션(`move_server`/`move_client`),
콜백 안 동기 호출 교착 재현(`sync_call_deadlock`). 인터페이스는 07장 작업 공간의 `tutorial_interfaces`를 씁니다.

## 빌드·테스트 (07장 작업 공간을 underlay로)

```bash
cd tutorials/ch07_node_topic && source /opt/ros/jazzy/setup.bash && colcon build
cd ../ch08_service_action
source ../ch07_node_topic/install/setup.bash
colcon build
colcon test && colcon test-result --all     # 11 tests, 0 failures, 1 skipped
source install/setup.bash
```

## 실행

```bash
ros2 run service_action_basics stats_server
ros2 run service_action_basics stats_client 0.5 1.5 4.0      # mean=2.000 min=0.500 max=4.000

ros2 run service_action_basics move_server
ros2 run service_action_basics move_client 0.4 1.0           # SUCCEEDED
ros2 run service_action_basics move_client 2.0 0.5 0.55      # 0.55초 뒤 취소 → CANCELED
ros2 run service_action_basics move_client 1.0 3.0           # 속도 초과 → 거부
ros2 action send_goal --feedback /move_distance tutorial_interfaces/action/MoveDistance "{distance_m: 0.3, speed_mps: 1.0}"
```

`sync_call_deadlock`은 `stats_server`를 띄운 상태에서 실행하면 응답을 받지 못하고 멈춥니다(Ctrl+C로 종료). 08-1 참고.
