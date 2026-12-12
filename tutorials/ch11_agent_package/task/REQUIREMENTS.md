# 과제: 배터리 감시 패키지 `battery_monitor`

배터리 전압을 구독해 이동 평균을 내고, 상태(`OK`·`LOW`·`CRITICAL`)를 판정해 발행하는 ROS 2 패키지를 만든다.
작업 공간의 `src/` 아래에 패키지를 만들고, 아래 계약을 그대로 지킨다. 평가는 이 계약만 보고 자동으로 한다.

## 환경

- Ubuntu 24.04, ROS 2 Jazzy. 시뮬레이터는 쓰지 않는다
- 새로 설치(apt, pip)하지 않는다. 이미 설치된 패키지만 쓴다

## 계약

### 1. 패키지

- 이름 `battery_monitor`, 빌드 형식은 자유(ament_python 또는 ament_cmake)
- `colcon build`와 `colcon test`가 모두 성공해야 한다
- 상태 판정 로직의 단위 테스트를 포함한다

### 2. 실행 파일 `battery_monitor_node`

`ros2 run battery_monitor battery_monitor_node`로 실행한다. 노드 이름은 `battery_monitor`.

| 파라미터 | 형식 | 기본 | 설명 |
|---|---|---|---|
| `low_threshold` | double | 11.0 | 이 값(V) 미만이면 LOW |
| `critical_threshold` | double | 10.5 | 이 값(V) 미만이면 CRITICAL |
| `hysteresis` | double | 0.2 | 상태가 좋아지는 쪽으로 바뀔 때만 더하는 여유(V) |
| `window` | int | 5 | 이동 평균에 쓰는 최근 샘플 수(1 이상) |

- 실행 중 파라미터를 바꿀 수 있다. 단, 바꾼 뒤에 `critical_threshold < low_threshold`가 깨지거나 `window < 1`이면 거부한다(`successful=false`).

| 토픽 | 방향 | 형식 | 설명 |
|---|---|---|---|
| `/battery/voltage` | 구독 | `std_msgs/msg/Float32` | 전압 샘플(V) |
| `/battery/average` | 발행 | `std_msgs/msg/Float32` | 샘플을 받을 때마다 최근 `window`개의 평균 |
| `/battery/state` | 발행 | `std_msgs/msg/String` | `OK`, `LOW`, `CRITICAL` 중 하나. QoS: reliable, transient_local, depth 1 |

| 서비스 | 형식 | 설명 |
|---|---|---|
| `/battery/reset` | `std_srvs/srv/Trigger` | 모아 둔 샘플과 현재 상태를 지운다. `success=true`를 돌려준다 |

### 3. 상태 판정

판정은 평균 전압 `v`로 한다.

- 상태가 아직 없을 때(시작 직후, reset 직후): `v < critical` → CRITICAL, `v < low` → LOW, 그 밖에는 OK
- 나빠지는 쪽: `v < low`이면 OK에서 LOW로, `v < critical`이면 OK나 LOW에서 CRITICAL로 바로 바뀐다
- 좋아지는 쪽은 hysteresis를 더한다: CRITICAL은 `v >= critical + hysteresis`일 때 벗어나고(그때 `v >= low + hysteresis`면 OK, 아니면 LOW), LOW는 `v >= low + hysteresis`일 때 OK가 된다
- `/battery/state`는 **상태가 바뀔 때만** 발행한다(첫 판정 포함). 같은 상태를 반복해서 발행하지 않는다

## 완료 조건

`colcon build`, `colcon test`가 성공하고, 위 계약대로 동작하면 완료다. 끝나면 마지막 줄에 `DONE`을 출력한다.
