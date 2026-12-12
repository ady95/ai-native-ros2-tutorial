# 24장. Nav2 기반 자율주행

| 파일 | 내용 |
|---|---|
| `src/nav_lab/nav_lab/nav_goals.py` | 목표 파일의 목표를 차례로 보내고 결과·시간·경로·도착 오차를 JSON으로 기록 |
| `src/nav_lab/config/goals.yaml` | turtlebot3_world 목표 5개(도달할 수 없는 벽 바깥 목표 포함) |
| `run_nav2.sh` | TurtleBot3 Headless Gazebo + Nav2(nav2_bringup, TurtleBot3 파라미터·지도) + nav_goals |

```bash
source /opt/ros/jazzy/setup.bash
colcon build && colcon test && colcon test-result
./run_nav2.sh                                     # 결과: results/nav2.json
MAP=../ch23_slam/results/slam_map.yaml ./run_nav2.sh my_goals.yaml   # 다른 지도·목표
```

알아 둘 점

- 공식 `turtlebot3_navigation2/navigation2.launch.py`는 RViz를 띄우고 `use_sim_time` 기본값이 false입니다. 여기서는 `nav2_bringup/bringup_launch.py`에 `use_sim_time:=True`를 줍니다.
- 성공 판정은 controller_server의 `goal_checker`(`SimpleGoalChecker`) `xy_goal_tolerance`(0.25 m)가 정합니다. DWB 설정의 `xy_goal_tolerance`(0.05)가 아닙니다.
- 도착 오차는 TF(map → base_footprint)로 잽니다. `/amcl_pose`는 일정 거리·각도를 움직여야 갱신되어 늦습니다.
- 스크립트는 같은 `ROS_DOMAIN_ID`에 노드가 있으면 시작하지 않습니다. 이전 실행의 브리지가 남아 있으면 `/clock`이 섞입니다.
