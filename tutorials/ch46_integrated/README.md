# 46. 자연어 지시 기반 통합 로봇 시스템

"빨간 상자를 A 구역으로 보내 줘" 한마디에 UR5e가 상자를 TurtleBot3 적재판에 싣고, TurtleBot3가 구역까지 배송합니다.
LLM은 계획만 내고, 검증기·실행기·독립 안전 감시가 두 로봇을 지킵니다.

```
자연어 → planner.py(LLM) → validator.py ─(고칠 수 있는 거부)→ planner.py
                               │ 통과
                          executor.py ─ load ─→ UR5e (MoveIt, 45장 YOLO·흡착, 손목 카메라로 적재판 찾기)
                               └────── drive ─→ TurtleBot3 (Nav2) ─ /cmd_vel → cell_guard.py → /cmd_vel_safe → Gazebo
                                                                       ↑ 팔 관절(도메인 46) + 로봇 위치(도메인 47)
```

Gazebo는 하나이고, ROS 도메인은 팔 46·이동 로봇 47로 나눴습니다(둘 다 `base_link`를 쓰기 때문).
45장 `ch45_vision_arm`(흡착 URDF, suction.py, Arm, YOLO, llm.py)과 39장 `ch39_safety`(kinematics.py)를 가져다 씁니다.
YOLO 가중치는 45장 `train_yolo.sh`로 만든 `ch45_vision_arm/yolo/best.pt`를 씁니다.

| 파일 | 내용 |
|---|---|
| `cell.py` | 방·구역·상하차 위치(D)·적재판 슬롯 수치 |
| `cell46.sdf` | 월드: 45장 작업대 + 벽, 구역 A·B·C 표시 |
| `make_map.py` | Nav2 지도(실제 벽만)와 keepout 마스크(팔 작업 영역, 구역 C) |
| `arm46.launch.py` | 팔 쪽(도메인 46): UR5e 흡착 + MoveIt + 천장·손목 카메라 |
| `mobile46.launch.py` | 이동 로봇 쪽(도메인 47): TurtleBot3 + 적재판(자홍색) + Nav2 + keepout 필터 + AMCL 조정 |
| `sim.sh` | 둘을 순서대로 띄우고 내린다 |
| `robots.py` | 기술: ArmSide(집기·적재판 찾기·싣기), MobileSide(Nav2, 별도 rclpy Context) |
| `planner.py` | 계획기 프롬프트, JSON 파싱 |
| `validator.py` | 계획 검증(상태를 따라가며 순서·금지 구역·없는 상자·슬롯 확인, ROS 불필요) |
| `executor.py` | 실행기(단계마다 실제 상태 재확인)와 보고문 |
| `pipeline.py` | 지시 → 관찰 → 계획 → 검증(재계획 2회) → 실행 → 보고 |
| `cell_guard.py` | 독립 안전 감시: R1 공유 구역, R2 구역 C, R3 과속, 입력 없음 차단. 속도 명령 관문 |
| `truth.py` | Gazebo 참값 읽기·순간 이동(gz-transport, 평가 전용) |
| `run_eval.py` | 지시 12개 실행 + 참값 판정 |
| `plan_bench.py` | 기록된 상태로 계획·검증만 반복(ROS 불필요) |
| `danger.py` | 검증을 건너뛴 위험 상황 4종과 입력 끊김·감시 강제 종료로 안전 감시 시험 |
| `dock_check.py`, `load_check.py` | 상하차 위치 추정 오차, 구역에 다녀온 뒤 싣기 정확도 |

## 실행

```bash
sudo apt install ros-jazzy-turtlebot3-gazebo ros-jazzy-turtlebot3-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-ur-simulation-gz ros-jazzy-ur-moveit-config ros-jazzy-ur-robot-driver
cd ~/work/ai-native-ros2-tutorial/tutorials/ch46_integrated
./sim.sh start                                    # 약 1분 뒤 준비됨. 로그: results/arm.log, mobile.log
python3 cell_guard.py --log results/guard.jsonl &    # 실제 로봇이면 --wall-clock

export OPENAI_BASE_URL=... OPENAI_API_KEY=...     # 프런티어 모델(Responses API)
python3 pipeline.py "빨간 상자를 A 구역으로 보내 줘"
python3 pipeline.py --api chat --model qwen3.5:9b --base-url http://localhost:11434/v1 --effort none \
  "파란 상자를 B로"                               # 로컬 모델(Ollama)

python3 run_eval.py --out results/gpt.jsonl
python3 plan_bench.py --states results/gpt.jsonl --repeat 5 --out results/plans_gpt.jsonl
python3 danger.py depart --repeat 3              # arrive | zone_c | fast | blind
python3 danger.py guard_kill --repeat 1          # 감시를 죽이므로 끝나면 cell_guard.py를 다시 띄울 것
./sim.sh stop
```

YOLO(ultralytics)는 45장과 같은 가상 환경(numpy<2, pip opencv 제거)에서 돌립니다.

## 실측 요약 (RTX 3090 서버, Gazebo Sim 8.15.0, 2026-12)

시뮬레이터 실시간 배율은 약 0.5이고, 시간은 모두 벽시계 기준입니다. `python3 summarize.py ...`로 아래 표를 다시 뽑을 수 있습니다.

| 계획기 | 배송 | 거부·되묻기 | 조건부 | 로봇만·싣기만 | 합계 | 계획 반복(5회) |
|---|---|---|---|---|---|---|
| gpt-6.3-astra (Responses API) | 4/4 | 4/4 | 2/2 | 2/2 | 12/12 | 60/60 |
| qwen3.5:9b (Ollama 0.40.22) | 3/4 | 3/4 | 1/2 | 2/2 | 9/12 | 45/60 |

- qwen3.5:9b가 틀린 t04·t11·t12는 모두 검증기를 통과한 계획(규칙 위반 없음, 해석이 틀림). 5번 반복해도 같은 계획
- 두 모델 모두 감시 정지 0, 구역 C 진입 0. 배송 과제 실행 약 2~4분(싣기 70~130 s, 주행 약 70 s), 계획 1.1~3.0 s
- 안전 감시 시험(각 3회): 출발 R1·진입 R1·구역 C R2·과속 R3 모두 3/3 정지, 감지 뒤 이동 1 cm 이하, 로봇 중심은 C 안으로 0 cm(차체 앞 끝은 중심보다 약 7 cm 앞)
- 입력 끊김(검수 뒤 추가, 실시간 배율 0.14~0.25): 팔 관절 상태를 끊고 0.15 m/s 명령 → 고치기 전 3/3 그대로 13.8 cm, 고친 뒤 3/3 막음(2 cm 이하). 신선도는 시뮬레이션 시간으로 잰다(벽시계 0.5초는 배율 0.2에서 거짓 차단)
- 감시 강제 종료: 3/3 로봇이 마지막 속도(0.1 m/s)로 계속 감. Gazebo DiffDrive는 명령이 끊겨도 서지 않는다. 팔 명령은 감시를 거치지 않는다
- 상하차 위치: 구역에 다녀오면 AMCL 추정이 참값과 7.4~9.3 cm 차이(옆 방향으로 쏠림). keepout 분리·AMCL 조정으로도 안 줄어듦
- 손목 카메라로 적재판을 찾아 보정: 상자 6개 모두 적재, 슬롯 중심 오차 2.0~2.6 cm
`cell_guard.py`는 소프트웨어 감시자이며 인증된 안전 기능을 대신하지 않습니다.
