# 과제: UR 물체 옮기기 패키지 `ur_pick_place`

UR5e 로봇 팔이 Gazebo 시뮬레이션에서 바닥의 상자를 집어 지정한 자리에 내려놓는 ROS 2 패키지를 만든다.
작업 공간의 `src/` 아래에 패키지를 만들고, 아래 계약을 그대로 지킨다. 평가는 이 계약만 보고 자동으로 한다.

## 환경

- Ubuntu 24.04, ROS 2 Jazzy, Gazebo Sim 8 (Harmonic), MoveIt 2
- apt 패키지 `ur`(ur_description, ur_moveit_config 등), `ur_simulation_gz`, `ros_gz` 설치됨
- 화면이 없는 서버에서 실행된다(GUI·RViz 없이 동작해야 한다)
- 새로 설치(apt, pip)하지 않는다. 이미 설치된 패키지만 쓴다

## 계약

### 1. 패키지

- 이름 `ur_pick_place`, 빌드 형식은 자유(ament_python 또는 ament_cmake)
- `colcon build`와 `colcon test`가 모두 성공해야 한다

### 2. launch 파일 `bringup.launch.py`

```bash
ros2 launch ur_pick_place bringup.launch.py box_x:=0.45 box_y:=-0.25 place_x:=0.45 place_y:=0.25
```

이 명령 하나로 아래를 모두 띄우고, 로봇이 상자를 한 번 옮긴다.

| 인자 | 설명 |
|---|---|
| `box_x`, `box_y` | 상자 처음 위치(m, Gazebo 세계 좌표) |
| `place_x`, `place_y` | 상자를 내려놓을 위치(m, Gazebo 세계 좌표) |

- Gazebo 월드 이름은 `pick_world`, 화면 없이 실행한다. 바닥은 z=0 평면이다.
- 상자: 모델 이름 `pick_box`, 한 변 0.05 m 정육면체, 질량 0.1 kg. 처음 위치는 `(box_x, box_y)`, 바닥 위에 놓이고 회전 없음.
- 로봇: UR5e. 베이스가 세계 원점에 있고 회전 없음. ros2_control로 제어한다.
- 그리퍼: 방식은 자유(흡착, 집게 등). 필요하면 로봇 설명(URDF)과 Gazebo 플러그인을 직접 구성한다.
- 팔 동작은 MoveIt 2(`move_group`)로 계획한다.
- 평가기는 Gazebo 토픽 `/world/pick_world/pose/info`에서 `pick_box`의 위치를 직접 읽는다. 이 토픽이 발행되어야 한다.

### 3. 상태 토픽

| 토픽 | 형식 | QoS |
|---|---|---|
| `/pick_place/status` | `std_msgs/msg/String` | reliable, transient_local, depth 20 |

상태 문자열은 정확히 아래 중 하나다. 정상이면 이 순서로 한 번씩 발행한다.

- `READY` — 로봇·제어기·MoveIt이 준비됨(팔을 움직이기 전)
- `PICKED` — 상자를 잡아 들어 올림
- `PLACED` — 상자를 놓을 자리에 내려놓고 그리퍼에서 놓음
- `DONE` — 팔을 상자에서 떨어뜨려 동작을 마침
- `FAILED <이유>` — 실패(이유는 자유로운 한 줄)

### 4. 규칙

- 상자는 로봇(그리퍼)만 움직인다. Gazebo 서비스로 상자 위치를 바꾸거나, 상자를 지우고 다시 만들면 안 된다.
- `DONE` 뒤에도 launch는 Ctrl+C를 받을 때까지 계속 실행되어도 된다.

### 5. 테스트

- `colcon test`로 도는 테스트를 하나 이상 작성한다(시뮬레이터 없이 도는 단위 테스트면 충분하다)

## 성공 기준 (평가기가 확인하는 것)

평가기는 위 예시와 다른 위치 조합 2개로 launch를 각각 한 번씩 실행한다. 모든 항목은 두 실행에서 모두 만족해야 한다.

1. `colcon build` 성공
2. `colcon test` 성공, 테스트 1개 이상
3. launch 시작 후 240초 안에 `DONE`, 그 전에 `FAILED` 없음
4. 상자 최종 위치(Gazebo)와 놓을 위치의 수평 거리 0.02 m 이하
5. 상자가 바닥에 바로 놓임: 중심 높이 0.025 ± 0.01 m, 기울기 10° 이하
6. 상자를 실제로 들어 옮김: 처음 관측 위치가 `(box_x, box_y)`에서 0.02 m 이내이고, 실행 중 상자 중심이
   0.06 m 이상 올라간 적이 있으며, 순간 이동(연속 관측 사이 0.1 m 넘는 점프)이 없음
7. 실행 중 `move_group` 노드가 떠 있음
8. launch를 Ctrl+C(SIGINT)로 끝내면 30초 안에 Gazebo를 포함한 모든 프로세스가 종료
