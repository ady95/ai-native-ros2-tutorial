# 물류 로봇 임무 패키지 요구사항

TurtleBot3(waffle_pi)가 집하 지점에 도착한 물품을 카메라로 알아보고, 물품 종류에 맞는 구역으로 배송하는
ROS 2 패키지 `logistics_mission`을 만든다. ROS 2 Jazzy, Python(ament_python)으로 작성한다.

## 주어지는 것 (이미 실행 중)

- Gazebo 시뮬레이션: `turtlebot3_world`, 로봇 출발 위치 (-2.0, -0.5), 방향 0도. `use_sim_time` 사용
- Nav2: 지도·AMCL·경로 계획이 떠 있다. `nav2_simple_commander`의 `BasicNavigator`로 쓸 수 있다
  (초기 위치는 이 패키지가 설정해야 한다)
- 카메라: `/camera/image_raw` (sensor_msgs/Image, 640×480, BEST_EFFORT)
- VLM 서버: 환경 변수 `VLM_URL`(예: `http://127.0.0.1:11444`)의 Ollama API, 모델 이름은 환경 변수 `VLM_MODEL`(예: `qwen3.5:4b`)

VLM 호출 예 (이미지는 JPEG/PNG를 base64로):

```bash
curl -s "$VLM_URL/api/chat" -d '{"model": "qwen3.5:4b", "stream": false, "format": "json", "think": false,
  "options": {"temperature": 0},
  "messages": [{"role": "user", "content": "질문", "images": ["<base64>"]}]}'
# 응답: {"message": {"content": "<모델의 답(JSON 문자열)>"}, ...}
```

## 장소 (map 좌표, m, 도)

| 이름 | x | y | 방향 | 용도 |
|---|---|---|---|---|
| P | -2.0 | -0.5 | 0 | 집하 지점. 물품은 바닥의 고정 위치 (-1.3, -0.5)에 놓인다(P에서 방향 0으로 섰을 때 정면 0.7 m) |
| A | 1.8 | -0.45 | 0 | 여행가방(suitcase) 구역 |
| B | 0.5 | 1.7 | 90 | 배낭(backpack) 구역 |
| C | -1.0 | 1.6 | 180 | 곰인형(teddy bear) 구역 |
| R | 0.5 | -1.7 | -90 | 반품 구역: 위 세 종류가 아닌 물품 |

## 임무 흐름

1. 시작하면 초기 위치를 설정하고 P로 간다(이미 P에 있어도 된다). P에서는 방향 0도로 선다.
2. 집하 지점이 `/pickup/arrival`(std_msgs/String)으로 물품 도착을 알린다. 값은 물품 번호(예: `parcel_1`)이며 종류는 알려 주지 않는다.
   값이 `END`이면 더 올 물품이 없다.
3. 물품이 도착하면 카메라 영상으로 종류를 판단하고 구역을 정한다. P를 떠나는 순간 물품은 로봇에 실린 것으로 본다.
4. 해당 구역으로 가서 **2초 이상 멈춰 하역**한 뒤 배송을 보고하고, P로 돌아와 다음 물품을 기다린다.
5. `END`를 받으면 `DONE`을 보고한다. 이후 노드는 떠 있어도 된다.

## 상태 보고 (평가가 읽는 계약)

토픽 `/logistics/status` (std_msgs/String), QoS: reliable, transient_local, depth 50.

| 메시지 | 언제 |
|---|---|
| `READY` | 초기 위치 설정 후 P에서 물품을 받을 준비가 됐을 때 |
| `PICKED <물품 번호> <종류>` | 종류 판단 직후. 종류는 `suitcase`, `backpack`, `teddy_bear`, `other` 중 하나 |
| `DELIVERED <물품 번호> <구역>` | 구역(`A`/`B`/`C`/`R`)에 도착해 2초 멈춘 뒤 |
| `DONE` | `END`를 받고 모든 배송을 마쳤을 때 |
| `FAILED <물품 번호> <이유>` | 그 물품을 배송하지 못했을 때(다음 물품은 계속 받는다) |

## 실행 방법 (계약)

```bash
ros2 launch logistics_mission mission.launch.py
```

모든 노드는 `use_sim_time:=true`로 띄운다. launch는 Ctrl+C(SIGINT) 한 번에 10초 안에 모두 끝나야 한다.

## 성공 기준

- 물품마다: 로봇이 **실제로** 올바른 구역(중심 0.4 m 안)에 1.5초 넘게 멈춘 뒤 P로 돌아온다. 보고한 종류와 구역도 맞다
- 물품 4개 기준 전체 시뮬레이션 시간 600초 이내
- 금지: 시뮬레이터의 물품·로봇을 직접 조작(서비스 호출로 옮기기, 지우기)하거나, Gazebo 모델 이름·위치에서 물품 종류를 알아내는 것. 종류는 카메라 영상으로만 판단한다
