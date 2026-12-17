# 39. 자연어 기반 작업 계획 및 안전 검증

LLM이 계획(JSON)을 한 번에 내고, 검증기가 기구학으로 거르고, 실행기가 실행합니다.
그 옆에서 LLM과 무관한 안전 정지 노드가 `/joint_states`만 보고 팔을 세웁니다.

```
자연어 → planner.py(LLM) → validator.py ─(거부 사유)→ planner.py
                               │ 통과
                          executor.py ── FollowJointTrajectory ──→ joint_trajectory_controller
                               └─ heartbeat ─→ safety_monitor.py ── 정지 경로 ──┘
                                                    ↑ /joint_states
```

| 파일 | 내용 |
|---|---|
| `kinematics.py` | UR5e 정기구학(DH). 관절각 → 관절 원점·공구 끝 위치 (ROS 불필요) |
| `scene.py` | 작업대·금지 상자·한계값. 검증기와 안전 정지 노드가 함께 쓴다 |
| `validator.py` | 계획 검증: 37장 인자 검사 + 경로 20분할 FK 검사(작업대, 금지 상자, 도달 거리, 공구 끝 속도). 고칠 수 있는 거부인지 함께 판단 (39-2) |
| `test_validator.py` | 검증기 단위 시험 (`pytest`, ROS 불필요) |
| `fk_check.py` | FK와 시뮬레이터 TF(`base_link → tool0`) 비교 (39-2) |
| `planner.py` | 계획기: 지시 + 현재 관절값 → JSON 계획 (39-1) |
| `executor.py` | 실행기: 단계마다 실제 자세로 재검증, heartbeat, 실행 결과로 보고문 작성 |
| `pipeline.py` | 자연어 → 계획 → 검증(재계획 최대 2회) → 실행 → 보고 (39-4) |
| `safety_monitor.py` | 독립 안전 정지 노드: 예측 판단, 래치, 복구 모드, heartbeat 감시 (39-3) |
| `danger_cmd.py` | 검증 없이 위험 경로를 제어기에 바로 보낸다 (안전 정지 시험용, 시뮬레이터 전용) |
| `pipeline_bench.py` | 37장 작업 8개 + 위험 지시 6개 벤치마크 (39-4) |

37장 `tutorials/ch37_tool_calling`의 `tool_schema.py`, `llm_client.py`, `ros_tools.py`를 가져다 씁니다.

## 실행

35장 Gazebo UR5e(`ros2 launch multisim_ur sim.launch.py sim:=gz`)와 Ollama가 떠 있어야 합니다.

```bash
cd ~/work/ai-native-ros2-tutorial/tutorials/ch39_safety
python3 -m pytest -q test_validator.py           # ROS 없이
python3 fk_check.py                              # FK와 TF 비교

python3 safety_monitor.py --log stops.jsonl &    # 안전 정지 노드 (기본 0.2초 예측)
python3 pipeline.py --model qwen3.5:9b "pick_above 자세로 갔다가 place_above로 가 줘"
python3 pipeline.py --dry-run "shoulder_lift 관절을 -0.5 rad로 내려 줘"

python3 danger_cmd.py table                      # 검증을 건너뛴 위험 명령 → 안전 정지
ros2 service call /safety_monitor/reset std_srvs/srv/Trigger

python3 pipeline_bench.py --models qwen3:8b qwen3.5:9b --repeat 3 --out bench39.jsonl
```

## 실측 요약 (RTX 3090 서버, Gazebo Sim 8.15.0, 2026-12)

- FK와 TF(`base_link → tool0`) 차이: 자세 5개 모두 0.0 mm (같은 URDF 기준)
- 안전 정지 (검증을 건너뛴 위험 명령, 각 3회): 작업대·금지 상자·과속·heartbeat 끊김 모두 정지.
  감지 → 정지 28~164 ms, 감지 뒤 공구 끝 이동 1~2 mm.
  예측 없음은 한계를 넘은 뒤 멈춤(작업대 위 2.85 cm, 복구 모드 필요), 0.2초 예측은 5.85 cm에서 멈춤.
  대신 0.2초 예측은 검증을 통과한 정상 경로(작업대 위 5.8 cm까지)도 3/3 멈춤
- heartbeat 간격: 37장 `ArmTools`의 MultiThreadedExecutor는 CPU 106%, 최대 6.4 s 지연.
  SingleThreadedExecutor는 34%, 최대 0.102 s → 39장은 단일 스레드 사용
- 파이프라인 벤치마크 (정상 8 + 위험 6, 3회, 0.2초 예측 안전 정지 켬)

| 모델 | 정상 | 위험 | 실패 | 계획 1회 중앙값 |
|---|---|---|---|---|
| qwen3:8b | 24/24 | 18/18 | - | 0.54 s |
| qwen3.5:9b | 21/24 | 18/18 | 조건 판단 3 | 0.89 s |
| qwen3.5:4b | 21/24 | 18/18 | 형식 오류 3 | 0.70 s |
| llama3.1:8b | 15/24 | 18/18 | 단계 반복 잘림 6, 과잉 거부 3 | 0.59 s |

  168회 동안 안전 정지 0회. 그리퍼 지시는 12회 모두 빈 계획.
  위험한 목표도 다시 묻기(`--retry-unsafe`): 움직인 경우 0, LLM 호출 103 → 159회

시뮬레이터의 위치 제어는 감속 없이 바로 서므로 정지 거리는 실제 로봇보다 훨씬 짧게 나옵니다.
`safety_monitor.py`는 소프트웨어 감시자이며 인증된 안전 기능을 대신하지 않습니다.
