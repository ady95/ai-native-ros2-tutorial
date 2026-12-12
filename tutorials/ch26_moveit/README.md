# 26장. MoveIt 2 개발 환경 구축

UR5e + Gazebo + MoveIt 2를 화면 없이 띄우고, Python에서 MoveGroup 액션을 직접 불러 팔을 움직입니다.
`moveit_basics` 패키지는 27·28장 예제도 함께 씁니다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build && colcon test && colcon test-result
./run_hello.sh 3              # launch → hello_move_group → 종료를 3회. 결과 results/hello_<i>.txt
./run_hello.sh 1 --no-wait    # 함정 재현: 제어기 준비 전에 요청하면 CONTROL_FAILED
```

| 파일 | 내용 |
|---|---|
| `src/moveit_basics/moveit_basics/client.py` | `MoveItClient`: 준비 대기, 관절·자세 목표, `/compute_ik`, 충돌 물체 추가·제거, 오류 코드 이름 |
| `src/moveit_basics/moveit_basics/hello_move_group.py` | 관절 목표 → 자세 목표 → 복귀 |
| `run_hello.sh` | `../01_common_robots/ur/ur_headless.launch.py`를 띄워 예제를 반복 실행 |

정상 결과: 세 단계 모두 `SUCCESS`, 자세 목표 위치 오차 수 mm.

검증 환경: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Sim 8.15, MoveIt 2.12.4, ur_simulation_gz 2.6.0, ur_moveit_config 3.10.0.
