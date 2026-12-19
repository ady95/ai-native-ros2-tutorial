# 45. AI 비전 기반 다관절 로봇 (PoC 2)

UR5e + 흡착 그리퍼가 천장 카메라로 상자 3개(빨강·초록·파랑)를 보고, 말 지시("빨간 상자를 놓을 자리로 옮겨 줘",
"로봇에서 가장 먼 상자를…", "노란 상자를…")를 수행합니다. 같은 과제 18개를 다섯 방식으로 풀어 비교합니다.
29장 `01_common_robots/ur/pick_place`의 MoveIt 동작을 가져다 씁니다.

| 파일 | 내용 |
|---|---|
| `pp45.launch.py`, `pp45.sdf`, `ur_suction45.urdf.xacro` | Gazebo + MoveIt, 상자 3개, 천장·손목 카메라 |
| `suction.py` | 흡착 판정: 컵 끝이 상자 윗면 중심에서 수평 2 cm·높이 1 cm 안일 때만 붙인다 |
| `arm.py` | 배치(실제 위치 확인·재시도), 집기·놓기, 픽셀↔바닥 좌표, 독립 판정 |
| `poc2.py` | 과제 18개, 방식 `scripted`·`classic`·`frontier`·`agent` |
| `llm.py` | Responses API(프런티어 모델)·Chat Completions(Ollama) 호출 |
| `make_yolo_data.py`, `train_yolo.sh` | 시뮬레이터 자동 라벨 → YOLO11n 학습(`yolo/best.pt`) |
| `record_demos.py` | VLA 시연 녹화(10 Hz, 천장·손목 영상 + 관절 + 흡착) |
| `vla/to_lerobot.py`, `vla/train.sh`, `vla/policy_server.py` | LeRobot 데이터셋 변환, SmolVLA 미세 조정, HTTP 정책 서버 |
| `vla_eval.py` | VLA 실행기(행동 묶음의 앞 N단계를 관절 궤적으로) |
| `summarize.py` | 결과 jsonl → 방식별 표 |
| `scripted.py`, `sim.sh` | 기준 동작 점검, 시뮬레이션 시작·종료 |

## 준비

- ROS 쪽: Jazzy + `ur_simulation_gz`, `ur_moveit_config`, `ur_robot_driver`(29장과 같음). 카메라 렌더링에 GPU가 필요합니다.
- YOLO: `--system-site-packages` 가상 환경에 `ultralytics`. NumPy를 2 미만으로 고정하고 pip의 `opencv-python`은 지웁니다(30장).
- VLA: 별도 환경에 `lerobot[smolvla,dataset]==0.7.1`. Docker라면 `--shm-size=8g`.
- 프런티어 모델: `OPENAI_API_KEY`(필요하면 `OPENAI_BASE_URL`). 로컬 모델: Ollama(`qwen3.5:9b`).

## 실행

```bash
cd ~/work/ai-native-ros2-tutorial/tutorials/ch45_vision_arm
./sim.sh start
python3 poc2.py scripted --out results/scripted.jsonl

python3 make_yolo_data.py ~/yolo45 --count 300 && ./train_yolo.sh ~/yolo45 40
python3 poc2.py classic --out results/classic.jsonl
python3 poc2.py frontier --model gpt-6.3-astra --out results/frontier_gpt.jsonl
python3 poc2.py agent --model gpt-6.3-astra --out results/agent_gpt.jsonl
python3 poc2.py agent --model qwen3.5:9b --api chat --base-url http://127.0.0.1:11434/v1 \
  --effort none --out results/agent_qwen9b.jsonl

python3 record_demos.py ~/demos45 --count 66
python vla/to_lerobot.py ~/demos45 ~/vla_ds            # lerobot 환경
vla/train.sh ~/vla_ds ~/vla_train 6000
python vla/policy_server.py ~/vla_train/checkpoints/006000/pretrained_model
python3 vla_eval.py --out results/vla.jsonl

python3 summarize.py results/*.jsonl
```

`results/`와 `yolo/`는 저장소에 넣지 않습니다.

## 실측 요약 (RTX 3090, 2026-12)

| 방식 | 색 지정 | 위치 관계 | 없는 물체 | 합계 |
|---|---|---|---|---|
| 상한선(실제 위치) | 9/9 | 6/6 | 3/3 | 18/18 |
| 전통 제어 + YOLO | 9/9 | 0/6 | 3/3 | 12/18 |
| 프런티어 모델(gpt-6.3-astra) 가리키기 | 9/9 | 4/6 | 3/3 | 16/18 |
| 로컬 VLM(qwen3.5:9b) 가리키기 | 3/9 | 0/6 | 3/3 | 6/18 |
| LLM Agent(gpt-6.3-astra) | 9/9 | 6/6 | 3/3 | 18/18 |
| LLM Agent(qwen3.5:9b) | 9/9 | 6/6 | 3/3 | 18/18 |
| VLA(SmolVLA, 시연 66회·6,000단계) | 0/9 | 0/6 | 0/3 | 0/18 |

- YOLO 라벨을 의도한 배치로 만들었을 때는 `set_pose` 실패로 라벨이 어긋나 파랑 재현율이 0.90이었습니다. 실제 위치로 만들자 mAP50 1.0.
- VLA는 학습에 쓴 배치에서 2/6, 처음 보는 배치에서 0/18. 시연 66회로는 위치 일반화가 되지 않았습니다.
