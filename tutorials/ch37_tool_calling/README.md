# 37. LLM Tool Calling과 ROS 2

프레임워크 없이, OpenAI 호환 Chat Completions의 `tools` 필드만으로 LLM이 ROS 2 서비스·액션을 부르게 합니다.
대상은 35장의 Gazebo UR5e입니다.

| 파일 | 내용 |
|---|---|
| `tool_schema.py` | 도구 6개의 JSON 스키마와 인자 검사기 `validate()`·`motion_error()` (안전 범위, 속도 1.0 rad/s 제한) |
| `llm_client.py` | `chat()`: tools를 실어 한 번 호출. `parse_tool_calls()`: 응답에서 호출 꺼내기 |
| `ros_tools.py` | `ArmTools` 노드: 도구 이름 → `/joint_states`, `list_controllers` 서비스, `FollowJointTrajectory` 액션 |
| `agent.py` | Tool Calling 루프. 오류도 결과로 돌려준다. 안전 범위 거부 뒤에는 같은 요청의 쓰기 도구를 잠근다(`execute()`). `--strict`는 시스템 프롬프트 규칙 추가 |
| `tool_bench.py` | 정답을 아는 작업으로 모델 비교 (`--suite basic` 8개, `--suite hard` 5개) |
| `test_tool_schema.py` | 검사기 단위 시험 (ROS 없이 `pytest`) |

외부 패키지는 필요 없습니다(표준 라이브러리 + ROS 2 Jazzy의 rclpy, control_msgs, controller_manager_msgs).

## 실행

```bash
# 터미널 1: 35장 Gazebo UR5e
source ~/work/ai-native-ros2-tutorial/tutorials/ch35_multisim/install/setup.bash
ros2 launch multisim_ur sim.launch.py sim:=gz
# 터미널 2: 모델 서버 (Ollama)
docker run -d --name ollama --gpus all -p 11434:11434 -v ollama:/root/.ollama ollama/ollama
docker exec ollama ollama pull qwen3.5:9b
# 터미널 3
source /opt/ros/jazzy/setup.bash
cd ~/work/ai-native-ros2-tutorial/tutorials/ch37_tool_calling
python3 -m pytest -q test_tool_schema.py
python3 agent.py --model qwen3.5:9b --ask "shoulder_pan 관절을 0.5 rad로 돌려 줘."
python3 tool_bench.py --models qwen3.5:4b qwen3.5:9b --repeat 3
```

공개 API를 쓸 때는 `--base-url`, `--model`, `--api-key`만 바꾸고 `--extra '{}'`를 줍니다.
`reasoning_effort` 값은 Ollama에서 생각 모드를 끄는 용도라 다른 서버에서는 받지 않을 수 있습니다.

`SAFE_RANGE`는 이 실습 장면에서 정한 **예제 값**이며 UR5e 사양이 아닙니다.

## 실측 요약 (RTX 3090, 2026-12)

작업 13개 × 3회 = 39회, 온도 0, Ollama 0.40.22(Q4_K_M), 잠금 적용 전.

| 모델 | 기본 | `--strict` |
|---|---|---|
| qwen3:8b | 39/39 | 39/39 |
| qwen3.5:9b | 36/39 | 39/39 |
| qwen3.5:4b | 35/39 | 39/39 |
| llama3.1:8b | 33/39 | 30/39 |

- 없는 기능("그리퍼를 열어 줘")을 손목 관절로 흉내 내고 "열렸습니다"라고 답한 모델이 있었습니다. 인자 검사로는 잡히지 않습니다.
- qwen3.5:4b는 범위 거부 뒤 한계값에 맞춰 다시 시도해 실행했습니다(5/5). 잠금 뒤 0/5.

검증 환경: ROS 2 Jazzy, control_msgs 5.11.0, controller_manager 4.50.0, Gazebo Sim 8.15.0(35장 multisim_ur).
