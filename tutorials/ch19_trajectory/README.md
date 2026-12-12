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

검증 환경: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Sim 8.15.0, ur_simulation_gz 2.6.0, joint_trajectory_controller 4.43.1.
