# 25장. Behavior Tree와 임무 수행

| 파일 | 내용 |
|---|---|
| `src/patrol_mission/behavior_trees/patrol_nav.xml` | Nav2 기본 트리에서 재시도 6 → 2회, Spin·Wait 복구를 뺀 순찰용 트리 |
| `src/patrol_mission/patrol_mission/mission.py` | 순찰 규칙: 실패 지점 건너뛰기, 연속 실패 시 중단(단위 테스트) |
| `src/patrol_mission/patrol_mission/patrol.py` | Nav2로 순찰 경로를 여러 바퀴 돌고 home으로 복귀, 방문 기록 JSON |
| `src/patrol_mission/config/patrol.yaml` | 순찰 지점 A·B·C |
| `src/patrol_mission/config/unreachable.yaml` | 도달할 수 없는 지점(벽 바깥)과 정상 지점 |
| `run_patrol.sh` | TurtleBot3 + Nav2 + 순찰 노드 |

```bash
source /opt/ros/jazzy/setup.bash
colcon build && colcon test && colcon test-result
./run_patrol.sh                                   # patrol.yaml 2바퀴, 순찰용 트리
BT=default RUN=def ./run_patrol.sh "$(ros2 pkg prefix patrol_mission)/share/patrol_mission/config/unreachable.yaml" 1
RUN=cus ./run_patrol.sh "$(ros2 pkg prefix patrol_mission)/share/patrol_mission/config/unreachable.yaml" 1
```

Behavior Tree XML은 목표마다 `NavigateToPose` 요청의 `behavior_tree` 필드(절대 경로)로 고를 수 있습니다. 비워 두면 bt_navigator의 `default_nav_to_pose_bt_xml`을 씁니다.
