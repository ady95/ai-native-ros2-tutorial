# UR Pick-and-Place (흡착 그리퍼, Gazebo + MoveIt 2)

UR5e 끝에 흡착컵을 달고, 바닥의 5 cm 상자를 집어 옆자리로 옮깁니다. 화면 없는 서버에서도 돌아갑니다.

```bash
./run_pick_place.sh        # 1회 → results/pp_1.json
./run_pick_place.sh 10     # 10회 반복
```

## 구성

| 파일 | 내용 |
|---|---|
| `ur_suction.urdf.xacro` | 공식 `ur_gz.urdf.xacro` + 흡착컵(5 cm) + Gazebo DetachableJoint 플러그인 |
| `pick_place.sdf` | 지면, 빨간 상자(0.45, -0.25), 놓을 자리 표시(0.45, 0.25) |
| `pick_place.launch.py` | UR Gazebo + MoveIt 2(화면 없이) + 흡착 명령·상자 위치 브리지 |
| `pick_place_check.py` | 아래 순서를 실행하고 Gazebo에서 읽은 상자 최종 위치로 성공을 판정 |

순서: 준비 자세 → 상자 위 10 cm → 직선 하강 → 흡착(`/gripper/attach`) → 직선 상승 → 놓을 자리 위 → 직선 하강 → 해제(`/gripper/detach`) → 상승 → 준비 자세

성공 기준: 모든 단계 성공, 상자 위치 오차 1 cm 미만, 기울기 5° 미만, 바닥에 놓임(높이 오차 5 mm 미만).

## 흡착은 어떻게 흉내 내나

Gazebo의 DetachableJoint 플러그인은 `/gripper/attach`를 받으면 컵과 상자를 **그 순간의 상대 위치 그대로** 고정 관절로 묶고, `/gripper/detach`를 받으면 풉니다.
마찰로 잡는 집게보다 안정적이지만, 미끄러짐이 전혀 없는 이상적인 흡착이라 실제 로봇보다 결과가 좋게 나옵니다.

MoveIt에는 같은 일을 계획 장면에서 따로 알려야 합니다. 흡착컵과 집은 상자를 `tool0`에 붙은 충돌 물체로 등록해야 상승·이동 경로가 상자까지 고려해서 계획됩니다.

## 알아 둘 점

- URDF 주석에 `콜론+공백`을 쓰면 launch가 시작하지 못합니다(`Unable to parse the value of parameter robot_description as yaml`). xacro가 주석을 남기고, launch_ros가 그 문자열을 YAML로 먼저 읽기 때문입니다.
- 흡착컵에 충돌 모델을 넣으면 MoveIt SRDF에 손목과의 충돌 예외가 없어 자기 충돌로 판정됩니다. 그래서 URDF에는 시각 모델만 두고, MoveIt에는 부착 충돌 물체로 알립니다.
- Gazebo는 URDF의 고정 관절을 합칩니다. `tool0`·흡착컵은 `wrist_3_link`에 합쳐지므로 DetachableJoint의 `parent_link`는 `wrist_3_link`입니다.
- `ros_gz_bridge`는 Gazebo의 `pose/info`(Pose_V)를 TF로 바꿀 때 이름을 버립니다. 상자 위치는 상자 모델에 붙인 OdometryPublisher(`/pick_box/pose`)로 받습니다.

검증 환경: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Sim 8.15.0, ur_simulation_gz 2.6.0, ur_moveit_config 3.10.0, MoveIt 2.12.4.
