# 13. TF2와 로봇 좌표계

`tf_practice` 패키지: TF 발행(`orbit_broadcaster`)과 조회(`frame_watcher`), tf2 Buffer 단위 테스트.

```bash
source /opt/ros/jazzy/setup.bash
cd ~/work/ai-native-ros2-tutorial/tutorials/ch13_tf
colcon build --symlink-install && colcon test && colcon test-result --verbose
source install/setup.bash

# 로봇 없이: 정적 + 동적 변환과 조회 (13-1)
ros2 launch tf_practice orbit_demo.launch.py

# TurtleBot3와 함께 (13-3): TF 조회, 트리 그림, 외삽 오류 관찰
./run_tf_check.sh
```
