# 23장. SLAM과 지도 생성

| 파일 | 내용 |
|---|---|
| `src/map_lab/map_lab/wander.py` | LiDAR만 보고 벽을 피해 돌아다니는 탐색 주행. 일정 간격으로 `/map`의 확인된 넓이를 기록 |
| `src/map_lab/map_lab/map_quality.py` | 저장한 지도(yaml + pgm)의 빈 곳·점유·미지 칸 수와 넓이 |
| `run_slam.sh` | TurtleBot3(turtlebot3_world) + SLAM Toolbox + 탐색 주행 → 지도 저장 → 품질 계산 |

```bash
source /opt/ros/jazzy/setup.bash
colcon build && colcon test && colcon test-result
./run_slam.sh 180                  # 시뮬레이션 180초 탐색. 결과: results/slam_map.{yaml,pgm}, wander.json, quality.json
ros2 run map_lab map_quality results/slam_map.yaml /opt/ros/jazzy/share/turtlebot3_navigation2/map/map.yaml
```

알아 둘 점

- SLAM 지도의 map 원점은 로봇 출발 위치입니다. 월드 좌표 (-2.0, -0.5)에서 출발해도 map에서는 (0, 0)입니다.
- SLAM Toolbox는 `/map`을 5초마다 냅니다. `map_saver_cli`의 기본 대기(2초)로는 저장이 실패할 수 있어 `save_map_timeout:=10.0`을 줍니다.
- 저장된 지도의 미지 칸(205)은 점유 확률 0.196입니다. 지도 YAML의 `free_thresh`(0.196)보다 조금 커서 미지로 남습니다. 이 값을 0.25로 바꾸면 미지가 빈 곳이 됩니다.
