# 10. DDS·RMW·QoS 이해

책 10장 실습 코드입니다. QoS를 파라미터로 바꿔 가며 발행자·구독자를 띄우고, 불일치를 진단합니다.

```bash
cd ~/work/ai-native-ros2-tutorial/tutorials/ch10_qos
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=54            # 다른 실습과 섞이지 않게
colcon build && colcon test && colcon test-result --verbose
source install/setup.bash

# 터미널 1, 2 — 불일치 재현
ros2 run qos_lab qos_pub --ros-args -p reliability:=best_effort
ros2 run qos_lab qos_sub --ros-args -p reliability:=reliable
# 터미널 3 — 진단
ros2 topic info -v /qos_chatter
```

| 파라미터 | 값 | 기본 |
|---|---|---|
| `reliability` | `reliable`, `best_effort` | `reliable` |
| `durability` | `volatile`, `transient_local` | `volatile` |
| `depth` | 정수 | 10 |
| `count` (발행자) | 보낼 개수, 0이면 계속 | 0 |
| `period_s` (발행자) | 발행 간격(초) | 0.5 |

`test/test_qos_matching.py`는 실제 rclpy 발행자·구독자로 조합별 수신 여부를 확인하는 회귀 테스트입니다.
