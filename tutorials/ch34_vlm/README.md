# 34. VLM·VLA·프런티어 모델 연동 비교

카메라 영상을 VLM(시각-언어 모델)에 질문하고 답을 ROS 2 토픽으로 발행합니다.
정답을 아는 질문으로 정확도·지연을 재고, 공개 VLA(SmolVLA)의 입력·출력을 확인합니다.

| 파일 | 내용 |
|---|---|
| `src/vlm_scene/vlm_scene/vlm_client.py` | OpenAI 호환 API로 영상+질문 보내기, JSON 해석, 0~1000 좌표 → 픽셀 (ROS 의존 없음) |
| `src/vlm_scene/vlm_scene/vlm_node.py` | VLM 장면 이해 노드: `/question` → `/vlm/answer`, `/vlm/detections` (34-2) |
| `vlm_bench.py` | ROS 없이 정답 있는 질문 5개 + 물체 상자 IoU 측정 (34-3) |
| `vla_probe.py` | SmolVLA에 영상·관절 상태·지시를 넣고 행동 묶음 모양과 추론 시간 확인 (34-1) |

장면은 30장 `vision_world`를 그대로 씁니다. `ch30_vision`을 먼저 빌드하세요.

## VLM 서버 (Ollama)

```bash
docker run -d --name ollama --gpus all -p 11434:11434 -v ollama:/root/.ollama ollama/ollama
docker exec ollama ollama pull qwen3.5:4b
docker exec ollama ollama pull qwen3.5:9b   # 선택
```

qwen3.5는 Ollama 0.17.1 이상이 필요합니다. 생각(thinking) 모드가 기본으로 켜져 있으므로
짧은 판단에는 `reasoning_effort`를 `none`으로 보냅니다.

## 빌드와 실행

```bash
cd ~/work/ai-native-ros2-tutorial/tutorials/ch34_vlm
source /opt/ros/jazzy/setup.bash
colcon build && colcon test && colcon test-result --verbose
source install/setup.bash

# 터미널 1: 30장 월드 (ch30_vision 작업 공간)
source ../ch30_vision/install/setup.bash
ros2 launch vision_basics vision_world.launch.py

# 터미널 2: VLM 노드
ros2 run vlm_scene vlm_node --ros-args -r image:=/camera/image -p use_sim_time:=true \
  -p base_url:=http://localhost:11434/v1 -p model:=qwen3.5:4b -p reasoning_effort:=none

# 터미널 3: 답 보기 / 터미널 4: 질문
ros2 topic echo /vlm/answer --field data
ros2 topic pub --once -w 1 /question std_msgs/msg/String "{data: detect}"
```

| 파라미터 | 기본값 | 뜻 |
|---|---|---|
| `base_url` | `http://localhost:11434/v1` | OpenAI 호환 서버 주소 |
| `model` | `qwen3.5:4b` | 모델 이름 |
| `api_key_env` | (빈 값) | API 키가 든 환경 변수 이름. 키 자체는 파라미터로 넘기지 않음 |
| `reasoning_effort` | (빈 값) | `none`이면 생각 모드 끔 |
| `period` | `0.0` | 0보다 크면 그 주기(초)마다 `periodic_question` 실행 |
| `periodic_question` | `detect` | 주기 실행할 질문 |
| `max_age` | `1.0` | 이보다 오래된 영상(초)으로는 질문하지 않음 |
| `timeout` | `60.0` | HTTP 타임아웃(초) |

## 측정

```bash
# 30장 image_probe로 저장한 frame.png 사용
python3 vlm_bench.py frame.png --base-url http://localhost:11434/v1 \
  --models qwen3.5:4b qwen3.5:9b --repeat 5 --fresh --extra '{"reasoning_effort": "none"}'

# VLA (ROS와 별개의 가상 환경 권장)
python3 -m venv ~/venvs/vla && ~/venvs/vla/bin/pip install "lerobot[smolvla]"
~/venvs/vla/bin/python vla_probe.py frame.png --task "pick up the red cube" --repeat 20
```

`smolvla_base`는 관절 5개+그리퍼 팔(SO-100 계열) 데이터로 학습된 모델입니다.
출력 행동을 UR5e에 그대로 보내지 마세요. 미세 조정 전에는 모양 확인용입니다.

## 검증 환경 (2026-12)

- ROS 2 Jazzy, Gazebo Sim 8.15.0, vision_msgs 4.1.1, cv_bridge 4.1.0 (RTX 3060 PC)
- Ollama 0.40.22 컨테이너, qwen3.5:4b·9b (Q4_K_M), RTX 3090 24 GB
- LeRobot 0.7.1, torch 2.15.0, transformers 5.22.2 (Python 3.12 컨테이너, RTX 3090)
