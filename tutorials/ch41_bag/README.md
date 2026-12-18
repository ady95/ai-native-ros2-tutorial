# 41장 — rosbag2와 Foxglove 기반 장애 분석, PoC 3

TurtleBot3 Nav2 순찰을 rosbag2(MCAP)로 기록하고, 장애를 주입해 그 흔적을 찾은 뒤,
버그 든 코드를 AI 에이전트에게 진단·수정하게 한다. 책 본문은 41-1 ~ 41-4.

```
/scan ─▶ fault_injector ─▶ /scan_in ─▶ scan_guard ─▶ /scan_guarded ─▶ Nav2 (AMCL, 코스트맵, collision_monitor)
```

## 구성

| 경로 | 역할 |
|---|---|
| `src/scan_guard/` | LiDAR 전처리 노드 `scan_guard`, 장애 주입 노드 `fault_injector`, 기록 요약 `bag_report` |
| `src/patrol_mission/` | 목표 4곳 순찰. 결과를 JSON으로 출력 (`config/patrol.yaml`) |
| `run_mission.sh` | Gazebo + scan_guard + Nav2 + 기록기 + 순찰을 한 번에. 결과는 `results/<이름>/` |
| `config/record_topics.txt` | 기록할 토픽 12개 |
| `mcap_check.py` | ROS 없이 MCAP을 읽어 토픽별 메시지 정의와 해석 가능 여부 확인 |
| `poc3/` | PoC 3: 버그 주입(`make_bug.py`), 사례 준비, 에이전트 실행, 판정 |

## 준비

ROS 2 Jazzy, Gazebo Harmonic, `ros-jazzy-navigation2`, `ros-jazzy-nav2-bringup`,
`ros-jazzy-turtlebot3*`, `ros-jazzy-rosbag2-storage-mcap`이 필요하다(04장).
24장 `ch24_nav2`의 `nav_lab`을 함께 빌드한다.

```bash
cd ~/work/ai-native-ros2-tutorial/tutorials/ch41_bag
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src ../ch24_nav2/src
colcon test --packages-select scan_guard && colcon test-result
```

## 41-1 기록

```bash
./run_mission.sh base_1                                # 12개 토픽, MCAP
RECORD=all ./run_mission.sh all_1                      # 모든 토픽(-a). 3 GB 넘게 커진다
RECORD=all PRESET=zstd_fast ./run_mission.sh all_fast  # MCAP 청크 압축
STORAGE=sqlite3 ./run_mission.sh sqlite_1
```

환경 변수는 `run_mission.sh` 머리 주석 참조. 기록기는 TERM으로 먼저 닫는다
(스크립트에서 띄운 `ros2 bag record`는 SIGINT를 무시할 수 있다).

## 41-2 분석

```bash
ros2 run scan_guard bag_report results/base_1/bag
ros2 run scan_guard bag_report results/base_1/bag --compare /scan /scan_guarded --json
pip install mcap mcap-ros2-support && python3 mcap_check.py results/base_1/bag/bag_0.mcap
```

## 41-3 장애 주입

```bash
FAULT=drop START=30 DURATION=10 ./run_mission.sh drop_1      # 센서 끊김
FAULT=delay START=30 DURATION=10 ./run_mission.sh delay_1    # 0.5 s 늦게 전달
FAULT=frame START=30 DURATION=10 ./run_mission.sh frame_1    # TF에 없는 frame_id
FAULT=phantom START=30 DURATION=10 ./run_mission.sh phantom_1  # 정면 0.3 m 가짜 장애물
```

`START`는 fault_injector가 첫 스캔을 받은 뒤의 시뮬레이션 시각(초).

## 41-4 PoC 3

```bash
cd poc3
./prepare_case.sh frame          # 버그 사본 빌드 + 순찰 + 증거 수집 → cases/frame/
./run_agent.sh frame L 1         # L: 임무 결과와 로그만 / R: + rosbag2 기록
./verify.sh frame_L_1            # 에이전트 수정본을 새 시뮬레이션에서 순찰 + 계약 검사
```

버그는 `frame`, `clock`, `swap`, `mirror` 4종(`make_bug.py`). 에이전트에게는 버그 사본만 준다.
`make_bug.py`, `check_contract.py`, 이 README는 정답지이므로 에이전트 작업 공간에 넣지 않는다.
Claude Code 2.1(`claude` 명령)이 필요하다.

## 측정 결과 (2026-12, ROS 2 Jazzy, rosbag2 0.26.11)

41-1 기록 크기 (같은 순찰, 시뮬레이션 시각 67~87 s)

| 기록 | 크기 | 기록기 CPU 시간 |
|---|---|---|
| 12개 토픽, MCAP | 9.3 MB | 14 s |
| 12개 토픽, sqlite3 | 13 MB | 20 s |
| 전부(-a, 129개), MCAP | 3.2 GB | 1분 41초 |
| 전부, rosbag2 zstd 파일 압축 | 428 MB | 2분 0초 |
| 전부, rosbag2 zstd 메시지 압축 | 555 MB | 3분 58초 |
| 전부, MCAP 청크 압축(zstd_fast) | 688 MB | 1분 37초 |

-a 용량의 93 %는 카메라 원본 영상과 DWB 디버그 토픽(/evaluation, /marker).
Nav2 액션 토픽(`/navigate_to_pose/_action/*`)은 MCAP에 메시지 정의가 빈 채로 기록된다(`mcap_check.py`).

41-4 PoC 3 (Claude Sonnet 5.5, 버그 4종 × L/R × 2회)

- 원인 지목 16/16 (사람 채점), 판정(새 순찰 4/4 + 계약 검사) 16/16.
  1회는 Nav2 위치 추정 기동 실패로 재판정
- L 평균 62 s, R 평균 88 s. R은 8회 모두 기록을 열었다
- R 4회가 bag_report의 빈틈(음수 지연, 전부 inf로 지워진 스캔, 시각이 바뀌어 짝 0개)을 찾아
  도구를 고쳤다. 지금 bag_report는 이를 반영한 판이다(PoC 3 실측은 반영 전 도구로 했다)
