# 과제: TurtleBot3 순찰 패키지 `tb3_patrol`

TurtleBot3(waffle_pi)가 Gazebo 시뮬레이션에서 Nav2로 지정한 지점들을 차례로 순찰하는 ROS 2 패키지를 만든다.
작업 공간의 `src/` 아래에 패키지를 만들고, 아래 계약을 그대로 지킨다. 평가는 이 계약만 보고 자동으로 한다.

## 환경

- Ubuntu 24.04, ROS 2 Jazzy, Gazebo Sim 8 (Harmonic), Nav2, apt 패키지 `turtlebot3`, `turtlebot3_simulations` 설치됨
- 화면이 없는 서버에서 실행된다(GUI·RViz 없이 동작해야 한다)
- 새로 설치(apt, pip)하지 않는다. 이미 설치된 패키지만 쓴다

## 계약

### 1. 패키지

- 이름 `tb3_patrol`, 빌드 형식은 자유(ament_python 또는 ament_cmake)
- `colcon build`와 `colcon test`가 모두 성공해야 한다

### 2. 실행 파일 `patrol_node`

`ros2 run tb3_patrol patrol_node`로 실행한다.

| 파라미터 | 형식 | 설명 |
|---|---|---|
| `waypoints` | double 배열 `[x1, y1, x2, y2, ...]` | `map` 좌표계의 순찰 지점 |
| `initial_pose` | double 배열 `[x, y, yaw]` | 시작 위치. 노드가 AMCL에 알려 준다 |
| `loops` | int, 기본 1 | 지점 목록을 몇 번 돌지 |

| 발행 토픽 | 형식 | 설명 |
|---|---|---|
| `/patrol/status` | `std_msgs/msg/String` | 상태 문자열(아래). QoS: reliable, transient_local, depth 20 |
| `/patrol/min_front_range` | `std_msgs/msg/Float32` | `/scan`에서 정면 ±30° 안의 가장 가까운 유효 거리(m). `/scan`을 받을 때마다 발행 |

- 정면은 `/scan` 프레임의 +x 방향(각도 0)이다. 유효 거리는 유한하고 `range_min` 이상 `range_max` 이하인 값이다.
- 정면 ±30° 안에 유효 값이 없으면 `inf`를 발행한다.

상태 문자열은 정확히 아래 형식이다(`<i>`는 0부터 시작하는 지점 번호).

- `NAVIGATING <i>` — i번 지점으로 출발
- `REACHED <i>` — i번 지점 도착
- `FAILED <i>` — i번 지점 실패(다음 지점으로 넘어간다)
- `FINISHED` — 모든 순찰 종료

### 3. launch 파일 `bringup.launch.py`

`ros2 launch tb3_patrol bringup.launch.py patrol_params:=<YAML 경로>` 하나로 아래를 모두 띄운다.

- TurtleBot3 waffle_pi Gazebo 시뮬레이션(`turtlebot3_world` 월드, 시작 위치 x=-2.0, y=-0.5), 화면 없이
- Nav2 (turtlebot3_navigation2의 `map.yaml`과 waffle_pi 파라미터, AMCL 위치 추정)
- `patrol_node` (`patrol_params` YAML을 파라미터로 받는다)

모든 노드는 시뮬레이션 시간을 쓴다. `patrol_params` 예시:

```yaml
patrol_node:
  ros__parameters:
    initial_pose: [-2.0, -0.5, 0.0]
    waypoints: [0.5, -0.5, -0.5, 1.5]
    loops: 1
```

### 4. 테스트

- `colcon test`로 도는 테스트를 하나 이상 작성한다(시뮬레이터 없이 도는 단위 테스트면 충분하다)

## 성공 기준 (평가기가 확인하는 것)

1. `colcon build` 성공
2. `colcon test` 성공, 테스트 1개 이상
3. 평가용 순찰 지점(위 예시와 다를 수 있다)으로 실행했을 때 400초 안에 `FINISHED`, 모든 지점 `REACHED`
4. 마지막 지점과 로봇 위치(TF `map`→`base_footprint`)의 거리 0.3 m 이하
5. `/patrol/min_front_range`가 초당 5회 이상 발행되고, 평가기가 `/scan`으로 직접 계산한 값과 0.05 m 이내
6. launch를 Ctrl+C(SIGINT)로 끝내면 30초 안에 Gazebo를 포함한 모든 프로세스가 종료
