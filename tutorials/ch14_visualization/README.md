# 14. RViz2와 Foxglove 시각화

화면 없는 서버에서 TurtleBot3를 Headless로 돌리고, 다른 PC의 Foxglove 앱으로 봅니다.

| 파일 | 내용 |
|---|---|
| `run_tb3_foxglove.sh` | TurtleBot3 Headless Gazebo + foxglove_bridge. 포트 충돌을 먼저 검사 |
| `fg_probe.py` | 앱 없이 bridge에 접속해 서버 기능과 채널 목록 출력(표준 라이브러리만 사용) |

```bash
sudo apt install -y ros-jazzy-foxglove-bridge
cd ~/work/ai-native-ros2-tutorial/tutorials/ch14_visualization
./run_tb3_foxglove.sh                         # 기본 포트 8765
FOXGLOVE_PORT=8766 ./run_tb3_foxglove.sh      # 포트가 이미 쓰이고 있을 때
PROBE_ONLY=1 FOXGLOVE_PORT=8766 ./run_tb3_foxglove.sh   # 채널 목록만 확인하고 종료
```

Foxglove 앱: Open connection → Foxglove WebSocket → `ws://<서버 주소>:<포트>`

- 3D 패널: Display frame `odom`, `/robot_description`·`/scan`·`/tf` 켜기
- Image 패널: `/camera/image_raw` (원격지는 `/camera/image_raw/compressed`)

foxglove_bridge 3.x는 웹소켓 하위 프로토콜 `foxglove.sdk.v1`을 씁니다(`foxglove.websocket.v1`만 보내면 400).
