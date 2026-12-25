# 19. 관절 및 궤적 제어

`trajectory_basics` 패키지: UR5e `joint_trajectory_controller`에 FollowJointTrajectory 액션을 보내고 추종 오차를 기록합니다. MoveIt 2는 쓰지 않습니다.

```bash
source /opt/ros/jazzy/setup.bash
cd ~/work/ai-native-ros2-tutorial/tutorials/ch19_trajectory
./run_trajectory.sh 5        # 결과: results/*.json
```

보내는 요청

| 결과 파일 | 내용 | 실측 결과 |
|---|---|---|
| `normal_<i>.json` | HOME → A → B → HOME, 12 s | 성공, 최대 추종 오차 약 0.415° |
| `wrong_joint.json` | 관절 이름 하나를 틀리게 | 목표 거부(제어기 로그에 이유) |
| `partial.json` | 관절 3개만 | 목표 거부(`allow_partial_joints_goal: false`) |
| `fast.json` | 같은 경로 3.6 s | 성공, 최대 추종 오차 약 1.38° |
| `fast_tight.json` | 3.6 s + 경로 허용 0.02 rad | `PATH_TOLERANCE_VIOLATED`, 1.55 s에 중단 |

`ur_sim_control.launch.py`를 `gazebo_gui:=false launch_rviz:=false initial_joint_controller:=joint_trajectory_controller`로 부릅니다.

## 정지 과정 재기

```bash
./run_stop.sh 0          # 기본: 취소하면 현재 위치 유지
./run_stop.sh 5          # decelerate_on_cancel, 최대 5 rad/s^2
./run_stop.sh 0 0.2      # Gazebo 위치 이득 0.2 (추종 지연 확인)
```

`make_controllers.py`가 설치된 `ur_controllers.yaml`을 복사해 시험용 설정을 만들고, `stop_test`가 1.33 rad/s로 움직이는 도중에 취소하거나 경로 허용 오차로 중단시킵니다. 결과는 `results/stop_d<감속도>_g<이득>/`의 `*.jsonl`(요약)과 `*.csv`(2 ms 간격 기록)입니다.

| 조건 | 멈출 때까지 | 더 간 각도 | 지연 `lag_ms` |
|---|---|---|---|
| 기본, 이득 0.1 | 0.08 s | 0.4° 지나쳤다가 복귀 | 18.0 |
| 감속 5 rad/s² | 0.31 s | 10.2° | 18.0 |
| 감속 10 rad/s² | 0.19 s | 5.1° | 18.0 |
| 기본, 이득 0.2 / 0.5 | 0.05 / 0.03 s | 0.4° 지나쳤다가 복귀 | 8.0 / 2.0 |

검증 환경: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Sim 8.15.0, ur_simulation_gz 2.6.0, joint_trajectory_controller 4.43.1.
