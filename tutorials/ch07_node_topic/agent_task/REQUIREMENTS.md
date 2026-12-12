# 과제: 전방 장애물 감시 노드 `obstacle_monitor`

## 목적
2D LiDAR 스캔에서 로봇 **전방 구간**의 가장 가까운 거리를 계산해 발행하고,
정해진 거리보다 가까우면 경고를 발행한다. TurtleBot3 같은 이동 로봇의 안전 감시에 쓴다.

## 패키지
- 이름 `obstacle_monitor`, 빌드 방식 ament_python, 실행 파일 이름 `obstacle_monitor`
- 노드 이름 `obstacle_monitor`
- 이 작업 공간의 `src/` 아래에 만든다. 다른 패키지를 설치하지 않는다(apt·pip 금지).

## 인터페이스 계약
| 구분 | 이름 | 타입 | 내용 |
|---|---|---|---|
| 구독 | `/scan` | `sensor_msgs/msg/LaserScan` | 센서 데이터 QoS(`qos_profile_sensor_data`)로 구독 |
| 발행 | `/obstacle/min_distance` | `std_msgs/msg/Float32` | 전방 구간의 유효한 최소 거리[m]. 유효한 값이 없으면 `inf` |
| 발행 | `/obstacle/warning` | `std_msgs/msg/Bool` | 최소 거리 < `warn_distance`이면 `true` |
| 파라미터 | `warn_distance` | double, 기본 0.5 | 경고 거리[m] |
| 파라미터 | `front_angle_deg` | double, 기본 60.0 | 전방 구간의 전체 폭[도]. 정면(0 rad) 기준 ±절반 |

## 동작 규칙
1. 스캔 한 개를 받을 때마다 두 토픽을 한 번씩 발행한다(스캔 주기와 같은 주기).
2. 각 빔의 각도는 `angle_min + i * angle_increment`이다. 각도를 -π~π로 정규화한 뒤 전방 구간 여부를 판단한다.
   TurtleBot3의 스캔은 0~2π 범위이므로 정면 근처 빔이 배열의 처음과 끝에 나뉘어 있다.
3. 유효한 거리: 유한한 값이고 `range_min` 이상, `range_max` 이하. `inf`, `nan`, 범위 밖 값은 무시한다.

## 완료 조건
- `colcon build`와 `colcon test`가 통과하고 `colcon test-result`에 실패가 없다.
- 거리 계산은 ROS 2와 분리된 순수 함수로 만들고 pytest 단위 테스트를 둔다.
  (각도 정규화, 0~2π 스캔의 정면 경계, 무효 값, 유효 값 없음 경우를 포함)
- Gazebo는 띄우지 않는다. 확인이 필요하면 직접 만든 LaserScan을 발행해 본다.
- 실행한 노드·프로세스는 끝나기 전에 모두 정리한다.
