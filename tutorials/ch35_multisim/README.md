# 35. ROS 2 기반 멀티 시뮬레이터 아키텍처

같은 UR5e 애플리케이션(집기-놓기 관절 경로)을 Gazebo Sim, MuJoCo, Isaac Sim에서 **코드 수정 없이** 돌립니다.
애플리케이션은 공통 계약(`/joint_states`, `FollowJointTrajectory` 액션, `/clock`, TF)만 보고,
시뮬레이터 차이는 ros2_control 하드웨어 플러그인(어댑터)이 흡수합니다.

```
app_cycle / contract_check  ──(계약: 토픽·액션·TF·시계)──  joint_trajectory_controller
                                                              │ ros2_control
            ┌──────────────────┬──────────────────────┬──────┴──────────────┐
   GazeboSimSystem    MujocoSystemInterface    TopicBasedSystem       GenericSystem
   (gz_ros2_control)  (mujoco_ros2_control)    (topic_based_ros2_control)  (mock)
            │                  │                      │ /isaac_joint_*
       Gazebo Sim 8        MuJoCo 3.12           Isaac Sim 6.2
```

| 파일 | 내용 |
|---|---|
| `src/multisim_ur/urdf/ur5e_multisim.urdf.xacro` | UR5e + `sim` 인자에 따라 바뀌는 `<ros2_control>` 하드웨어 블록 (35-1, 35-2) |
| `src/multisim_ur/config/controllers.yaml` | 네 경우가 함께 쓰는 제어기 설정 |
| `src/multisim_ur/launch/sim.launch.py` | `sim:=gz\|mujoco\|isaac\|mock` |
| `src/multisim_ur/multisim_ur/contract.py` | 계약: 관절 이름, 액션 이름, 경유점, 허용 오차 |
| `src/multisim_ur/multisim_ur/contract_check.py` | 계약 점검 C1~C6 (35-3) |
| `src/multisim_ur/multisim_ur/app_cycle.py` | 애플리케이션: 집기-놓기 경로 N회, 추종 오차·실시간 배율 기록 (35-3, 35-4) |
| `isaac/ur5e_topic_bridge.py`, `isaac/run_isaac.sh` | Isaac Sim 쪽 장면·관절 토픽 (33장 스크립트 변형). `--gain-scale`, `--force-scale`은 진단용 |
| `get_mujoco_model.sh` | MuJoCo Menagerie에서 UR5e MJCF만 받기 |
| `run_sim.sh` | 시뮬레이터 하나를 띄워 계약 점검 → 애플리케이션 → 정리 |

## 설치

```bash
sudo apt install ros-jazzy-ur-description ros-jazzy-ros2-controllers ros-jazzy-gz-ros2-control \
  ros-jazzy-ros-gz ros-jazzy-mujoco-ros2-control
./get_mujoco_model.sh                       # ~/work/mujoco_menagerie (약 30 MB)

# Isaac Sim을 쓸 때만: topic_based_ros2_control은 apt에 없어 소스로 빌드
mkdir -p ~/work/tb_ws/src && cd ~/work/tb_ws/src
git clone -b 0.3.0 https://github.com/PickNikRobotics/topic_based_ros2_control.git
cd .. && colcon build && source install/setup.bash

cd ~/work/ai-native-ros2-tutorial/tutorials/ch35_multisim
colcon build --symlink-install && source install/setup.bash
```

## 실행

```bash
./run_sim.sh mock          # 시뮬레이터 없이 계약만 (CI용)
./run_sim.sh gz            # Gazebo Sim Headless
./run_sim.sh mujoco        # MuJoCo Headless
# Isaac Sim: 다른 터미널에서 먼저 띄운다 (33장과 같은 요구 사항)
ROS_DOMAIN_ID=0 isaac/run_isaac.sh --realtime --duration 1800
./run_sim.sh isaac
```

직접 나눠 실행하려면:

```bash
ros2 launch multisim_ur sim.launch.py sim:=mujoco
ros2 run multisim_ur contract_check --sim-time
ros2 run multisim_ur app_cycle --cycles 3 --seg-time 2 --sim-time
```

## 실측 요약 (RTX 3090 서버, 2026-12)

| | Gazebo | MuJoCo | Isaac Sim |
|---|---|---|---|
| 계약 점검 C1~C6 | 6/6 | 6/6 | 6/6 |
| 앱, 경유점 간격 2초 | 3/3 | 3/3 | **0/3** (손목 토크 한계) |
| 앱, 경유점 간격 3초 | 3/3 | 3/3 | 3/3 |
| 최대 추종 오차 (2초 / 3초) | 0.043 / 0.028 rad | 0.22 / 0.15 rad | 0.26~0.30 / 0.036~0.049 rad |

Isaac Sim에서 간격 2초가 실패한 원인과 진단 과정은 35-4를 참고하세요.

검증 환경: Ubuntu 24.04 컨테이너(ros:jazzy), Gazebo Sim 8.15.0, gz_ros2_control 1.2.20,
mujoco_ros2_control 0.1.4(MuJoCo 3.12.0), MuJoCo Menagerie UR5e(c78175e),
topic_based_ros2_control 0.3.0, Isaac Sim 6.2.0 컨테이너, controller_manager 4.50.0,
joint_trajectory_controller 4.43.1, ur_description 3.6.1.
