# 09. Parameter와 Launch

책 09장 실습 코드입니다. 파라미터 선언·검사, YAML 설정, Python launch(인자·조건·include·네임스페이스)를 다룹니다.

```bash
cd ~/work/ai-native-ros2-tutorial/tutorials/ch09_param_launch
source /opt/ros/jazzy/setup.bash
colcon build && colcon test && colcon test-result --verbose
source install/setup.bash

ros2 launch param_launch_demo pair.launch.py robot_name:=tb3 rate_hz:=5.0
ros2 launch param_launch_demo multi.launch.py            # /robot1, /robot2 두 쌍
ros2 launch param_launch_demo pair.launch.py node_name:=beat   # 09-3 함정 재현: YAML 값이 적용되지 않음
```

| 노드 | 파라미터 | 토픽 |
|---|---|---|
| `heartbeat` | `robot_name`, `message`, `rate_hz`(0.1–50) | 발행 `heartbeat` (String) |
| `monitor` | `timeout_s` | 구독 `heartbeat`, 발행 `status` (`OK`/`STALE`) |
