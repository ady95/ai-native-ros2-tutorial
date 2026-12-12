# 07. Node와 Topic

| 폴더 | 내용 | 책 |
|---|---|---|
| `src/tutorial_interfaces` | 사용자 정의 메시지 `RobotStatus`, 08장용 서비스 `ComputeStats`, 액션 `MoveDistance` | 07-3, 08장 |
| `src/topic_basics` | 발행자 `talker`, 구독자 `listener`, `status_publisher`와 테스트 | 07-2, 07-3 |
| `agent_task/` | AI 에이전트에게 준 과제(`REQUIREMENTS.md`, `prompt.txt`, `review_prompt.txt`), 독립 점검 스크립트, 기준 답안 | 07-4 |
| `agent_result/` | Claude Code(Sonnet 5.5)가 만들고 검토 반영까지 마친 `obstacle_monitor` 패키지 | 07-4 |

## 빌드·테스트

```bash
cd tutorials/ch07_node_topic
source /opt/ros/jazzy/setup.bash
colcon build                     # src/ 의 두 패키지
colcon test && colcon test-result --all
source install/setup.bash
ros2 run topic_basics talker     # 다른 터미널: ros2 run topic_basics listener
```

## 07-4 에이전트 과제 점검

`agent_task/`와 `agent_result/`에는 같은 이름의 패키지(`obstacle_monitor`)가 있어 `COLCON_IGNORE`로 최상위 빌드에서 뺐습니다.
각 폴더 안에서 `--base-paths src`로 빌드합니다.

```bash
cd agent_result                  # 또는 agent_task/reference
colcon build --base-paths src && colcon test --base-paths src && colcon test-result --all
source install/setup.bash
python3 ../agent_task/check_obstacle_monitor.py result.json    # reference에서는 ../check_obstacle_monitor.py
```

직접 에이전트에게 맡긴 작업 공간(책 07-4의 `~/work/ws07_agent`)에서는 그냥 `colcon build` 후 같은 점검 스크립트를 실행합니다.

노드를 `ros2 run`으로 띄우고 직접 만든 LaserScan을 10 Hz로 발행하며 두 출력 토픽만 관찰해 9개 항목을 판정합니다(약 20초).
다른 실습과 섞이지 않게 `ROS_DOMAIN_ID`를 따로 지정해 실행하세요.

실측 기록(2026-12): 1회차 10턴·83초·1.03 USD, 점검 9/9, 단위 테스트 14/14. 검토에서 maintainer 개인 정보,
린트 테스트 누락(추가 시 flake8 4건), Ctrl+C 종료 코드 1을 발견. 검토 반영 2회차 31턴·114초·0.59 USD →
테스트 17/17, 점검 9/9, 종료 코드 0. 에이전트 결과는 실행마다 다를 수 있습니다.
